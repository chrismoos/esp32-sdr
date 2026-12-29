/* SPDX-License-Identifier: Apache-2.0 */
#pragma once

#define XTOS_SET_INTLEVEL(level) (sim_masked = (level), 0u)
#define XTOS_RESTORE_INTLEVEL(level) ((void)(level), sim_masked = 0)
extern int sim_masked;
