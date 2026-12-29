/* SPDX-License-Identifier: Apache-2.0 */
/*
 * void iqb_unpack_pie(const uint32_t *src, int16_t *i, int16_t *q, size_t n);
 * void iqb_halve4_pie(const int16_t *in, int16_t *out, size_t groups);
 * void iqb_halve6_pie(const int16_t *in, int16_t *out, size_t groups);
 * void iqb_mix_pie(int16_t *i, int16_t *q, const int16_t *table, size_t groups);
 * Bit-exact with the C versions. Clobber q0..q7, QACC, SAR and SAR_BYTE.
 */
	.section .dram1.iqb_rx, "aw"
	.align	16
rx_ones:
	.rept 8
	.short 1
	.endr
halve6_taps:
	.short 1, 5, 10, 10, 5, 1, 0, 0

	.section .iram1.iqb_rx, "ax"
	.literal_position
	.align	4
	.global	iqb_unpack_pie
	.type	iqb_unpack_pie, @function
iqb_unpack_pie:
	entry	a1, 32
	srli	a5, a5, 3
	movi	a6, rx_ones
	ee.vld.128.ip	q5, a6, 0
	loopnez	a5, .Lun_end
	ee.vld.128.ip	q0, a2, 16
	ee.vld.128.ip	q1, a2, 16
	ssai	4
	ee.vsr.32	q2, q0
	ee.vsr.32	q3, q1
	ssai	6
	ee.vsl.32	q0, q0
	ee.vsl.32	q1, q1
	ee.vunzip.16	q2, q3
	ee.vunzip.16	q0, q1
	ee.vmul.s16	q2, q2, q5
	ee.vmul.s16	q0, q0, q5
	ee.vst.128.ip	q2, a3, 16
	ee.vst.128.ip	q0, a4, 16
.Lun_end:
	retw.n
	.size	iqb_unpack_pie, . - iqb_unpack_pie

/* 8 outputs. \e0 and \o0 hold the even and odd inputs, \e1 and \o1 receive the next ones. */
	.macro	HALVE4 e0, o0, e1, o1
	ee.vld.128.ip	\e1, a2, 16
	ee.vld.128.ip	\o1, a2, 16
	ee.vunzip.16	\e1, \o1
	ee.src.q	q4, \e0, \e1
	ee.vadds.s16	q5, \o0, q4
	ee.src.q	q4, \o0, \o1
	ee.vadds.s16	q6, q5, q5
	ee.vadds.s16	q5, q5, \e0
	ee.vadds.s16	q6, q6, q4
	ee.vadds.s16	q5, q5, q6
	ee.vst.128.ip	q5, a3, 16
	.endm

	.align	4
	.global	iqb_halve4_pie
	.type	iqb_halve4_pie, @function
iqb_halve4_pie:
	entry	a1, 32
	srli	a4, a4, 1
	movi	a5, 2
	wur.sar_byte	a5
	ee.vld.128.ip	q0, a2, 16
	ee.vld.128.ip	q1, a2, 16
	ee.vunzip.16	q0, q1
	loopnez	a4, .Lh4_end
	HALVE4	q0, q1, q2, q3
	HALVE4	q2, q3, q0, q1
.Lh4_end:
	retw.n
	.size	iqb_halve4_pie, . - iqb_halve4_pie

	.macro	HALVE6 e0, o0, e1, o1
	ee.vld.128.ip	\e1, a2, 16
	ee.vld.128.ip	\o1, a2, 16
	ee.zero.qacc
	ee.vunzip.16	\e1, \o1
	ee.vsmulas.s16.qacc \e0, q6, 0
	ee.vsmulas.s16.qacc \o0, q6, 1
	wur.sar_byte	a5
	ee.src.q	q4, \e0, \e1
	ee.src.q	q5, \o0, \o1
	ee.vsmulas.s16.qacc q4, q6, 2
	ee.vsmulas.s16.qacc q5, q6, 3
	wur.sar_byte	a6
	ee.src.q	q4, \e0, \e1
	ee.src.q	q5, \o0, \o1
	ee.vsmulas.s16.qacc q4, q6, 4
	ee.vsmulas.s16.qacc q5, q6, 5
	ee.srcmb.s16.qacc q4, a7, 0
	ee.vst.128.ip	q4, a3, 16
	.endm

	.align	4
	.global	iqb_halve6_pie
	.type	iqb_halve6_pie, @function
iqb_halve6_pie:
	entry	a1, 32
	srli	a4, a4, 1
	movi	a5, halve6_taps
	ee.vld.128.ip	q6, a5, 0
	movi	a5, 2
	movi	a6, 4
	movi	a7, 5
	ee.vld.128.ip	q0, a2, 16
	ee.vld.128.ip	q1, a2, 16
	ee.vunzip.16	q0, q1
	loopnez	a4, .Lh6_end
	HALVE6	q0, q1, q2, q3
	HALVE6	q2, q3, q0, q1
.Lh6_end:
	retw.n
	.size	iqb_halve6_pie, . - iqb_halve6_pie

	.align	4
	.global	iqb_mix_pie
	.type	iqb_mix_pie, @function
iqb_mix_pie:
	entry	a1, 32
	ssai	15
	loopnez	a5, .Lmix_end
	ee.vld.128.ip	q0, a2, 0
	ee.vld.128.ip	q1, a3, 0
	ee.vld.128.ip	q2, a4, 16
	ee.vld.128.ip	q3, a4, 16
	ee.vmul.s16	q4, q0, q2
	ee.vmul.s16	q5, q1, q3
	ee.vmul.s16	q6, q1, q2
	ee.vmul.s16	q7, q0, q3
	ee.vadds.s16	q4, q4, q5
	ee.vsubs.s16	q6, q6, q7
	ee.vst.128.ip	q4, a2, 16
	ee.vst.128.ip	q6, a3, 16
.Lmix_end:
	retw.n
	.size	iqb_mix_pie, . - iqb_mix_pie
