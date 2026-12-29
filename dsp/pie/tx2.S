/* SPDX-License-Identifier: Apache-2.0 */
/*
 * void iqb_tx2_pie(uint32_t *dst, const struct iqb_tx2_rails *rails, const struct iqb_tx2_step *steps, size_t blocks,
 *                  struct iqb_tx2_tail *tail, const struct iqb_tx2_table *table);
 * Bit-exact with iqb_tx2_c. Clobbers q0..q7, QACC, SAR and SAR_BYTE.
 */
#define Q_FROM_I  672 /* offsetof(struct iqb_tx2_rails, q) */
#define TX2_SHIFT 14

	.section .dram1.iqb_tx2, "aw"
	.align	16
tx2_const:
	.rept 8
	.short 16               /* half a DAC LSB at half scale */
	.endr
	.rept 4
	.short 64, 1            /* after the shift by 6: I in 15:0, Q >> 6 in 31:16 */
	.endr
	.rept 4
	.long 0xfffff
	.endr

	.section .iram1.iqb_tx2, "ax"
	.literal_position
	.align	4

/* \out = 8 inputs at a10 times 8 lanes at a9. */
	.macro	RAIL out
	ee.ld.128.usar.ip q0, a10, 16
	ee.vld.128.ip	q1, a10, 0
	ee.zero.qacc
	ee.src.q	q0, q0, q1
	ee.vld.128.ip	q2, a9, 16
	ee.vld.128.ip	q3, a9, 16
	ee.vsmulas.s16.qacc.ld.incp q4, a9, q2, q0, 0
	ee.vsmulas.s16.qacc.ld.incp q2, a9, q3, q0, 1
	ee.vsmulas.s16.qacc.ld.incp q3, a9, q4, q0, 2
	ee.vsmulas.s16.qacc.ld.incp q4, a9, q2, q0, 3
	ee.vsmulas.s16.qacc.ld.incp q2, a9, q3, q0, 4
	ee.vsmulas.s16.qacc.ld.incp q3, a9, q4, q0, 5
	ee.vsmulas.s16.qacc q2, q0, 6
	ee.vsmulas.s16.qacc q3, q0, 7
	ee.srcmb.s16.qacc \out, a11, 0
	.endm

/* \h -> \h = full-scale samples, \avg = the midpoints before them. */
	.macro	MIDPOINTS h, avg, step
	ee.vld.128.ip	q0, a6, 0
	ee.vadds.s16	\h, \h, q4
	mv.qr		\avg, \h
	ee.vst.128.ip	\h, a6, \step
	ee.slci.2q	\avg, q0, 1
	ee.vadds.s16	\avg, \avg, \h
	ee.vadds.s16	\h, \h, \h
	.endm

	.macro	PACK q
	ee.vmul.s16	\q, \q, q0
	ee.vsr.32	\q, \q
	ee.andq		\q, \q, q1
	ee.vst.128.ip	\q, a2, 16
	.endm

	.global	iqb_tx2_pie
	.type	iqb_tx2_pie, @function
iqb_tx2_pie:
	entry	a1, 32
	movi	a13, tx2_const
	movi	a11, TX2_SHIFT
	movi	a15, Q_FROM_I - 16
	ssai	6
	loopnez	a5, .Ltx2_end
	l16ui	a8, a4, 0
	l16ui	a10, a4, 2
	addi	a4, a4, 4
	add	a8, a8, a7
	add	a10, a10, a3
	mov	a9, a8
	RAIL	q5
	mov	a9, a8
	add	a10, a10, a15
	RAIL	q7
	mov	a14, a13
	ee.vld.128.ip	q4, a14, 16
	MIDPOINTS q5, q2, 16
	MIDPOINTS q7, q3, -16
	ee.vld.128.ip	q0, a14, 16
	ee.vzip.16	q2, q3
	ee.vzip.16	q5, q7
	ee.vld.128.ip	q1, a14, 16
	ee.vzip.32	q2, q5
	ee.vzip.32	q3, q7
	PACK	q2
	PACK	q5
	PACK	q3
	PACK	q7
.Ltx2_end:
	retw.n
	.size	iqb_tx2_pie, . - iqb_tx2_pie
