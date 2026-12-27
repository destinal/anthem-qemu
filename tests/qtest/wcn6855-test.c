/*
 * QTest: the wcn6855's switches given with -device, before the card is set up, and changed while it runs
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "libqtest.h"
#include "qobject/qdict.h"

static void set_bool(QTestState *qts, const char *name, bool value)
{
    qtest_qmp_assert_success(qts, "{'execute': 'qom-set', 'arguments': {'path': '/machine/peripheral/wifi',"
                             " 'property': %s, 'value': %i}}", name, value);
}

static void test_switch(const void *name)
{
    QTestState *qts = qtest_initf("-M q35 -nodefaults -device pcie-root-port,id=rp0 "
                                  "-device wcn6855,id=wifi,bus=rp0,%s=on", (const char *)name);

    qtest_system_reset(qts);
    set_bool(qts, name, false);
    set_bool(qts, name, true);
    qtest_system_reset(qts);
    qtest_quit(qts);
}

int main(int argc, char **argv)
{
    static const char *const names[] = { "fw-hang", "fw-crash", "gtk-rekey", "ptk-rekey", "replay" };

    g_test_init(&argc, &argv, NULL);
    for (int i = 0; i < ARRAY_SIZE(names); i++) {
        g_autofree char *path = g_strdup_printf("wcn6855/%s", names[i]);

        qtest_add_data_func(path, names[i], test_switch);
    }
    return g_test_run();
}
