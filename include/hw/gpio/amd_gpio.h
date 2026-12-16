/*
 * AMD FCH GPIO controller (ACPI AMDI0030), as on Ryzen laptops.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#ifndef HW_GPIO_AMD_GPIO_H
#define HW_GPIO_AMD_GPIO_H

#define TYPE_AMD_GPIO "amd-gpio"

/* the pins with a register of their own: _UID 0's bank */
#define AMD_GPIO_PINS 184

/*
 * A device's line into pin @n: qdev_get_gpio_in(gpio, n). The level is the
 * electrical one (an active-low interrupt line is 0 while it asks).
 */

#endif
