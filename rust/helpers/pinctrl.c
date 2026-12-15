// SPDX-License-Identifier: GPL-2.0

#include <linux/pinctrl/consumer.h>

/* Without CONFIG_PINCTRL or CONFIG_PM these are inline stubs. */
#if !defined(CONFIG_PINCTRL) || !defined(CONFIG_PM)
__rust_helper int rust_helper_pinctrl_pm_select_default_state(struct device *dev)
{
	return pinctrl_pm_select_default_state(dev);
}

__rust_helper int rust_helper_pinctrl_pm_select_sleep_state(struct device *dev)
{
	return pinctrl_pm_select_sleep_state(dev);
}
#endif
