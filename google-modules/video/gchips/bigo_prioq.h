/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Copyright 2021 Google LLC.
 *
 * Author: Ruofei Ma <ruofeim@google.com>
 */

#ifndef _BIGO_PRIOQ_H_
#define _BIGO_PRIOQ_H_

#include "bigo_priv.h"

int bigo_acquire_hw(struct bigo_core *core, struct bigo_inst *inst);
void bigo_release_hw(struct bigo_core *core);
void bigo_abort_prioq(struct bigo_core *core);
bool clear_job_from_prioq(struct bigo_core *core, struct bigo_inst *inst);

#endif /* _BIGO_PRIOQ_H_ */
