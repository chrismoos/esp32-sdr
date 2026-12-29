/* SPDX-License-Identifier: Apache-2.0 */
/*
 * void iqb_fir_pie(struct iqb_fir_job *job);
 * Bit-exact with iqb_fir_c. Clobbers q0, q1, q2, q4, ACCX, SAR and SAR_BYTE.
 */
#define JOB_I       0
#define JOB_Q       4
#define JOB_OUT_I   8
#define JOB_OUT_Q   12
#define JOB_TABLE   16
#define JOB_NOUT    20
#define JOB_GROUPS  24
#define JOB_PHASES  28
#define JOB_POS     32
#define JOB_FRAC    36
#define JOB_STEP    40
#define JOB_STEP_FR 44
#define ROOM        48 /* locals */
#define FIR_SHIFT   15

	.section .iram1.iqb_fir, "ax"
	.literal_position

/* a15 = the taps at a13 times the samples at a14 (any 2-byte alignment). */
	.macro	DOT label
	ee.zero.accx
	ee.ld.128.usar.ip q0, a14, 16
	ee.vld.128.ip	q1, a14, 16
	loopnez	a7, \label
	ee.vld.128.ip	q4, a13, 16
	ee.src.q.qup	q2, q0, q1
	ee.vmulas.s16.accx.ld.ip q1, a14, 16, q2, q4
\label:
	ee.srs.accx	a15, a12, 0
	clamps	a15, a15, 15
	.endm

	.align	4
	.global	iqb_fir_pie
	.type	iqb_fir_pie, @function
iqb_fir_pie:
	entry	a1, ROOM
	l32i	a3, a2, JOB_NOUT
	beqz	a3, .Lfir_done
	l32i	a7, a2, JOB_GROUPS
	l32i	a8, a2, JOB_POS
	l32i	a9, a2, JOB_FRAC
	l32i	a4, a2, JOB_OUT_I
	l32i	a5, a2, JOB_OUT_Q
	l32i	a6, a2, JOB_PHASES
	add	a6, a6, a6
	movi	a12, FIR_SHIFT
.Lfir_next:
	muluh	a13, a9, a6
	slli	a10, a7, 4
	addi	a13, a13, 1
	srli	a13, a13, 1
	mull	a13, a13, a10
	l32i	a11, a2, JOB_TABLE
	l32i	a14, a2, JOB_I
	add	a13, a13, a11
	addx2	a14, a8, a14
	mov	a11, a13
	DOT	.Lfir_i
	s16i	a15, a4, 0
	l32i	a14, a2, JOB_Q
	mov	a13, a11
	addx2	a14, a8, a14
	addi	a4, a4, 2
	DOT	.Lfir_q
	s16i	a15, a5, 0
	l32i	a10, a2, JOB_STEP_FR
	l32i	a11, a2, JOB_STEP
	addi	a5, a5, 2
	add	a9, a9, a10
	add	a8, a8, a11
	bgeu	a9, a10, .Lfir_no_carry
	addi	a8, a8, 1
.Lfir_no_carry:
	addi	a3, a3, -1
	bnez	a3, .Lfir_next
	s32i	a8, a2, JOB_POS
	s32i	a9, a2, JOB_FRAC
.Lfir_done:
	retw.n
	.size	iqb_fir_pie, . - iqb_fir_pie
