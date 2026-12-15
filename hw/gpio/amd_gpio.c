/*
 * AMD FCH GPIO controller, ACPI AMDI0030 (also AMD0030, AMDI0031).
 *
 * On Ryzen laptops the I2C HID touchpad's interrupt is a GpioInt on this
 * controller, which signals one shared I/O APIC line (7 on real boards) for
 * all its pins. Written from the register layout that Linux's pinctrl-amd and
 * OpenBSD's amdgpio use; no code of either.
 *
 * One 32-bit register per pin at pin * 4, bank 0 only (184 pins; _UID 0):
 *   7:0   debounce              8     level triggered (else edge)
 *   10:9  active: 0 high/rising, 1 low/falling, 2 both edges
 *   11    interrupt enable: the pin's status follows the line
 *   12    interrupt mask: 1 delivers the status to the controller's line
 *   15:13 wake in S0i3, S3, S4  16    the pin's level, read only
 *   18:17 drive strength        20, 21 pull up, pull down
 *   22, 23 output value, output enable
 *   24, 25 software input value, software input enable
 *   28    interrupt status, write 1 to clear (edge); level: live
 *   29    wake status, write 1 to clear (never set here)
 * Pin 63's place, 0xfc, is the master register: writing bit 29 is the end of
 * interrupt. 0x2f8 and 0x2fc: one bit per group of four pins with an
 * interrupt pending, 46 groups.
 *
 * The controller raises its line again only after an end of interrupt: once
 * the line has dropped (every pending pin cleared or masked), nothing more
 * comes until bit 29 is written. Linux, OpenBSD and FreeBSD all write it
 * after each round, so a driver that forgets it gets one interrupt only.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "qapi/error.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "hw/acpi/laptop.h"
#include "hw/acpi/aml-build.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "hw/gpio/amd_gpio.h"
#include "migration/vmstate.h"
#include "system/address-spaces.h"

OBJECT_DECLARE_SIMPLE_TYPE(AmdGpioState, AMD_GPIO)

#define GPIO_NAME       "GPIO"
#define GPIO_SIZE       0x400

#define PIN_LEVEL_TRIG  (1u << 8)
#define PIN_ACTIVE      (3u << 9)
#define   ACTIVE_HIGH   0
#define   ACTIVE_LOW    1
#define   ACTIVE_BOTH   2
#define PIN_INT_EN      (1u << 11)
#define PIN_INT_MASK    (1u << 12)
#define PIN_STS         (1u << 16)
#define PIN_PULL_UP     (1u << 20)
#define PIN_OUT_VALUE   (1u << 22)
#define PIN_OUT_EN      (1u << 23)
#define PIN_SW_IN       (1u << 24)
#define PIN_SW_EN       (1u << 25)
#define PIN_INT_STS     (1u << 28)
#define PIN_WAKE_STS    (1u << 29)
#define PIN_READ_ONLY   (PIN_STS | PIN_INT_STS | PIN_WAKE_STS)

#define REG_MASTER      0xfc
#define   MASTER_EOI    (1u << 29)
#define MASTER_PIN      (REG_MASTER / 4)
#define REG_STATUS0     0x2f8
#define REG_STATUS1     0x2fc
#define STATUS_GROUPS   46

struct AmdGpioState {
    ISADevice parent_obj;

    MemoryRegion mmio;
    qemu_irq irq;

    uint32_t regs[AMD_GPIO_PINS];
    uint32_t master;
    bool latched[AMD_GPIO_PINS];        /* an edge seen, not cleared yet */
    bool armed;                         /* may raise the line: an EOI came */
    bool line;

    /* what the devices on the pins drive; kept over a reset */
    bool in[AMD_GPIO_PINS];
    bool driven[AMD_GPIO_PINS];

    char *hid;
    uint32_t base;
    uint8_t isa_irq;
};

static bool pin_level(AmdGpioState *s, int pin)
{
    uint32_t r = s->regs[pin];

    if (r & PIN_OUT_EN) {
        return r & PIN_OUT_VALUE;
    }
    if (r & PIN_SW_EN) {
        return r & PIN_SW_IN;
    }
    if (s->driven[pin]) {
        return s->in[pin];
    }
    return r & PIN_PULL_UP;             /* nothing on it */
}

static int pin_active(uint32_t r)
{
    return (r & PIN_ACTIVE) >> 9;
}

/* the status bit: an edge latched, or a level that holds now */
static bool pin_status(AmdGpioState *s, int pin)
{
    uint32_t r = s->regs[pin];

    if (!(r & PIN_LEVEL_TRIG)) {
        return s->latched[pin];
    }
    if (!(r & PIN_INT_EN)) {
        return false;
    }
    switch (pin_active(r)) {
    case ACTIVE_HIGH:
        return pin_level(s, pin);
    case ACTIVE_LOW:
        return !pin_level(s, pin);
    default:
        return false;                   /* both edges means nothing here */
    }
}

static bool pin_pending(AmdGpioState *s, int pin)
{
    return pin != MASTER_PIN && (s->regs[pin] & PIN_INT_MASK) &&
           pin_status(s, pin);
}

static void amd_gpio_update(AmdGpioState *s)
{
    bool pending = false;

    for (int pin = 0; pin < AMD_GPIO_PINS && !pending; pin++) {
        pending = pin_pending(s, pin);
    }
    if (!pending && s->line) {
        s->armed = false;               /* the next one waits for an EOI */
    }
    s->line = pending && s->armed;
    qemu_set_irq(s->irq, s->line);
}

/* the line of @pin went from @was to @now: an edge may latch */
static void pin_changed(AmdGpioState *s, int pin, bool was, bool now)
{
    uint32_t r = s->regs[pin];
    bool hit;

    if (was == now || (r & PIN_LEVEL_TRIG) || !(r & PIN_INT_EN)) {
        return;
    }
    switch (pin_active(r)) {
    case ACTIVE_HIGH:
        hit = now;
        break;
    case ACTIVE_LOW:
        hit = !now;
        break;
    default:
        hit = true;
        break;
    }
    if (hit) {
        s->latched[pin] = true;
    }
}

static void amd_gpio_set_input(void *opaque, int pin, int level)
{
    AmdGpioState *s = opaque;
    bool was;

    if (pin < 0 || pin >= AMD_GPIO_PINS || pin == MASTER_PIN) {
        return;
    }
    was = pin_level(s, pin);
    s->in[pin] = level;
    s->driven[pin] = true;
    pin_changed(s, pin, was, pin_level(s, pin));
    amd_gpio_update(s);
}

static uint32_t status_group(AmdGpioState *s, int group)
{
    for (int pin = group * 4; pin < group * 4 + 4 && pin < AMD_GPIO_PINS;
         pin++) {
        if (pin_pending(s, pin)) {
            return 1;
        }
    }
    return 0;
}

static uint64_t amd_gpio_read(void *opaque, hwaddr addr, unsigned size)
{
    AmdGpioState *s = opaque;
    int pin = addr / 4;
    uint32_t v = 0;

    if (addr == REG_MASTER) {
        return s->master;
    }
    if (addr == REG_STATUS0 || addr == REG_STATUS1) {
        int first = addr == REG_STATUS0 ? 0 : 32;

        for (int g = first; g < first + 32 && g < STATUS_GROUPS; g++) {
            v |= status_group(s, g) << (g - first);
        }
        return v;
    }
    if (pin >= AMD_GPIO_PINS) {
        qemu_log_mask(LOG_UNIMP, "amd-gpio: read of 0x%" HWADDR_PRIx "\n",
                      addr);
        return 0;
    }
    v = s->regs[pin];
    if (pin_level(s, pin)) {
        v |= PIN_STS;
    }
    if (pin_status(s, pin)) {
        v |= PIN_INT_STS;
    }
    return v;
}

static void amd_gpio_write(void *opaque, hwaddr addr, uint64_t v,
                           unsigned size)
{
    AmdGpioState *s = opaque;
    int pin = addr / 4;
    bool was;

    if (addr == REG_MASTER) {
        s->master = v & ~MASTER_EOI;
        if (v & MASTER_EOI) {
            s->armed = true;
        }
        amd_gpio_update(s);
        return;
    }
    if (pin >= AMD_GPIO_PINS) {
        qemu_log_mask(addr == REG_STATUS0 || addr == REG_STATUS1 ?
                      LOG_GUEST_ERROR : LOG_UNIMP,
                      "amd-gpio: write of 0x%" PRIx64 " to 0x%" HWADDR_PRIx
                      "\n", v, addr);
        return;
    }
    was = pin_level(s, pin);
    /* a level pin's status is the line itself: writing 1 clears nothing */
    if ((v & PIN_INT_STS) && !(s->regs[pin] & PIN_LEVEL_TRIG)) {
        s->latched[pin] = false;
    }
    s->regs[pin] = v & ~PIN_READ_ONLY;
    if (s->regs[pin] & PIN_LEVEL_TRIG) {
        s->latched[pin] = false;
    }
    pin_changed(s, pin, was, pin_level(s, pin));
    amd_gpio_update(s);
}

static const MemoryRegionOps amd_gpio_ops = {
    .read = amd_gpio_read,
    .write = amd_gpio_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
    .impl = { .min_access_size = 4, .max_access_size = 4 },
};

static void amd_gpio_reset(DeviceState *dev)
{
    AmdGpioState *s = AMD_GPIO(dev);

    memset(s->regs, 0, sizeof(s->regs));
    memset(s->latched, 0, sizeof(s->latched));
    s->master = 0;
    s->armed = true;
    s->line = false;
    qemu_irq_lower(s->irq);
}

static char *amd_gpio_get_path(Object *obj, Error **errp)
{
    return acpi_laptop_path(ISA_DEVICE(obj), GPIO_NAME);
}

static void amd_gpio_build_aml(AcpiDevAmlIf *adev, Aml *scope)
{
    AmdGpioState *s = AMD_GPIO(adev);
    Aml *dev = aml_device(GPIO_NAME);
    Aml *crs = aml_resource_template();
    uint32_t irq = s->isa_irq;

    aml_append(dev, aml_name_decl("_HID", aml_string("%s", s->hid)));
    aml_append(dev, aml_name_decl("_CID", aml_string("%s", s->hid)));
    aml_append(dev, aml_name_decl("_UID", aml_int(0)));
    aml_append(dev, aml_name_decl("_STA", aml_int(0x0f)));
    /* as real boards have it: one line for every pin, shared */
    aml_append(crs, aml_interrupt(AML_CONSUMER, AML_LEVEL, AML_ACTIVE_LOW,
                                  AML_SHARED, &irq, 1));
    aml_append(crs, aml_memory32_fixed(s->base, GPIO_SIZE, AML_READ_WRITE));
    aml_append(dev, aml_name_decl("_CRS", crs));
    aml_append(scope, dev);
}

static void amd_gpio_realize(DeviceState *dev, Error **errp)
{
    AmdGpioState *s = AMD_GPIO(dev);

    if (!acpi_laptop_only_one(dev, errp)) {
        return;
    }
    if (strcmp(s->hid, "AMDI0030") && strcmp(s->hid, "AMD0030") &&
        strcmp(s->hid, "AMDI0031")) {
        error_setg(errp, "hid must be AMDI0030, AMD0030 or AMDI0031");
        return;
    }
    if (s->isa_irq >= ISA_NUM_IRQS) {
        error_setg(errp, "irq must be below %d", ISA_NUM_IRQS);
        return;
    }
    s->irq = isa_get_irq(ISA_DEVICE(dev), s->isa_irq);
    memory_region_init_io(&s->mmio, OBJECT(s), &amd_gpio_ops, s,
                          TYPE_AMD_GPIO, GPIO_SIZE);
    memory_region_add_subregion(get_system_memory(), s->base, &s->mmio);
    qdev_init_gpio_in(dev, amd_gpio_set_input, AMD_GPIO_PINS);
}

static const VMStateDescription vmstate_amd_gpio = {
    .name = TYPE_AMD_GPIO,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(regs, AmdGpioState, AMD_GPIO_PINS),
        VMSTATE_UINT32(master, AmdGpioState),
        VMSTATE_BOOL_ARRAY(latched, AmdGpioState, AMD_GPIO_PINS),
        VMSTATE_BOOL(armed, AmdGpioState),
        VMSTATE_BOOL(line, AmdGpioState),
        VMSTATE_BOOL_ARRAY(in, AmdGpioState, AMD_GPIO_PINS),
        VMSTATE_BOOL_ARRAY(driven, AmdGpioState, AMD_GPIO_PINS),
        VMSTATE_END_OF_LIST()
    },
};

static const Property amd_gpio_properties[] = {
    DEFINE_PROP_STRING("hid", AmdGpioState, hid),
    DEFINE_PROP_UINT32("base", AmdGpioState, base, 0xfed81500),
    DEFINE_PROP_UINT8("irq", AmdGpioState, isa_irq, 7),
};

static void amd_gpio_instance_init(Object *obj)
{
    AmdGpioState *s = AMD_GPIO(obj);

    s->hid = g_strdup("AMDI0030");
}

static void amd_gpio_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->desc = "AMD FCH GPIO controller (ACPI AMDI0030)";
    dc->realize = amd_gpio_realize;
    dc->vmsd = &vmstate_amd_gpio;
    dc->hotpluggable = false;
    device_class_set_legacy_reset(dc, amd_gpio_reset);
    device_class_set_props(dc, amd_gpio_properties);
    set_bit(DEVICE_CATEGORY_MISC, dc->categories);
    ACPI_DEV_AML_IF_CLASS(klass)->build_dev_aml = amd_gpio_build_aml;
    object_class_property_add_str(klass, "acpi-path", amd_gpio_get_path,
                                  NULL);
    object_class_property_set_description(klass, "acpi-path",
        "where the controller is in the ACPI namespace");
}

static const TypeInfo amd_gpio_types[] = {
    {
        .name = TYPE_AMD_GPIO,
        .parent = TYPE_ISA_DEVICE,
        .instance_size = sizeof(AmdGpioState),
        .instance_init = amd_gpio_instance_init,
        .class_init = amd_gpio_class_init,
        .interfaces = (const InterfaceInfo[]) {
            { TYPE_ACPI_DEV_AML_IF },
            { }
        },
    },
};

DEFINE_TYPES(amd_gpio_types)
