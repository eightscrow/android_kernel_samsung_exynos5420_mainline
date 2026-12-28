/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Samsung S6TNMR7 mDNIe AUTO UI register tables
 *
 * Copyright (c) 2014-2015 Samsung Electronics
 */
#ifndef __MDNIE_LITE_TABLE_CH_H
#define __MDNIE_LITE_TABLE_CH_H

static const unsigned char AUTO_UI_1[] = {
	/* start */
	0xBA, // Start offset 0x0982, base B1h
	0x03, // data_width 00  lce_module 0  lcd_bypass 0  lcd_roi 00  algo_module 1  algo_bypass 1
	0x30, // algo_roi 00  ascr_module 1  ascr_bypass 1  ascr_roi 00  roi_type 00
	0x00, // roi0_x_start 00000000
	0x00, // roi0_x_start 0000  roi0_x_end 0000
	0x00, // roi0_x_end 00000000
	0x00, // roi0_y_start 00000000
	0x00, // roi0_y_start 0000  roi0_y_end 0000
	0x00, // roi0_y_end 00000000
	0x00, // roi1_x_start 00000000
	0x00, // roi1_x_start 0000  roi1_x_end 0000
	0x00, // roi1_x_end 00000000
	0x00, // roi1_y_start 00000000
	0x00, // roi1_y_start 0000  roi1_y_end 0000
	0x00, // roi1_y_end 00000000
	0xa0, // hsize 10100000
	0x06, // hsize 0000  vsize 0110
	0x40, // vsize 01000000
	0x62, // gain 110000 cgain 10
	0x48, // cgain 0100  scene_on 1  scene_tran 000
	0x14, // scene_tran 0  min_diff 0010100
	0xb3, // illum_gain 10110011
	0x87, // ref_offset 10000111
	0x40, // ref_offset 0  ref_gain 1000000
	0x36, // ref_gain 00  hbsize 110  vbsize 110
	0xfa, // bth 11111010
	0x5a, // bin_size_ratio 0101101  dth 0
	0xe5, // dth 11  min_ref_offset 100101
	0x83, // min_ref_offset 10  gamma 0  cs 0 sharpen 0 nr 0 mask_th 11
	0xfc, // mask_th 111111  sharpen_weight 00
	0x15, // sharpen_weight 00010101
	0x14, // max_plus 00010100
	0x02, // max_plus 000  max_minus 00010
	0x81, // max_minus 100000  cs_gain 01
	0x00, // cs_gain 00000000
	0x00, // curve_1_b
	0x20, // curve_1_a
	0x00, // curve_2_b
	0x20, // curve_2_a
	0x00, // curve_3_b
	0x20, // curve_3_a
	0x00, // curve_4_b
	0x20, // curve_4_a
	0x00, // curve_5_b
	0x20, // curve_5_a
	0x00, // curve_6_b
	0x20, // curve_6_a
	0x00, // curve_7_b
	0x20, // curve_7_a
	0x00, // curve_8_b
	0x20, // curve_8_a
	0x00, // curve_9_b
	0x20, // curve_9_a
	0x00, // curve_10_b
	0x20, // curve_10_a
	0x00, // curve_11_b
	0x20, // curve_11_a
	0x00, // curve_12_b
	0x20, // curve_12_a
	0x00, // curve_13_b
	0x20, // curve_13_a
	0x00, // curve_14_b
	0x20, // curve_14_a
	0x00, // curve_15_b
	0x20, // curve_15_a
	0x00, // curve_16_b
	0x20, // curve_16_a
	0x00, // curve_17_b
	0x20, // curve_17_a
	0x00, // curve_18_b
	0x20, // curve_18_a
	0x00, // curve_19_b
	0x20, // curve_19_a
	0x00, // curve_20_b
	0x20, // curve_20_a
	0x00, // curve_21_b
	0x20, // curve_21_a
	0x00, // curve_22_b
	0x20, // curve_22_a
	0x00, // curve_23_b
	0x20, // curve_23_a
	0x00, // curve_24_b
	0xff, // curve_24_a
};

static const unsigned char AUTO_UI_2[] = {
	0xBA, // Start offset 0x09D4, base B1h
	0x05, // ascr_strength 00000  ascr_on 1  skin_cb 01
	0x9e, // skin_cb 100111  skin_cr 10
	0xa4, // skin_cr 101001  up_distance 00
	0x5c, // up_distance 010111  down_distance 00
	0xa4, // down_distance 101001  right_distance 00
	0x64, // right_distance 011001  left_distance 00
	0x9c, // left_distance 100111  up_divided_distance 00
	0x16, // up_divided_distance 00010110
	0x42, // up_divided_distance 01000010
	0xc0, // up_divided_distance 11  down_divided_distance 000000
	0xc7, // down_divided_distance 11000111
	0xd0, // down_divided_distance 110100 right_divided_distance 00
	0x14, // right_divided_distance 00010100
	0x7b, // right_divided_distance 01111011
	0x00, // right_divided_distance 00  left_divided_distance 000000
	0xd2, // left_divided_distance 11010010
	0x0f, // left_divided_distance 000011  ascr_skin_Rr 11
	0xfc, // ascr_skin_Rr 111111  ascr_skin_Rg 00
	0x00, // ascr_skin_Rg 000000  ascr_skin_Rb 00
	0x03, // ascr_skin_Rb 000000  ascr_skin_Yr 11
	0xff, // ascr_skin_Yr 111111  ascr_skin_Yg 11
	0xfc, // ascr_skin_Yg 111111  ascr_skin_Yb 00
	0x03, // ascr_skin_Yb 000000  ascr_skin_Mr 11
	0xfc, // ascr_skin_Mr 111111  ascr_skin_Mg 00
	0x03, // ascr_skin_Mg 000000  ascr_skin_Mb 11
	0xff, // ascr_skin_Mb 111111  ascr_skin_Wr 11
	0xff, // ascr_skin_Wr 111111  ascr_skin_Wg 11
	0xff, // ascr_skin_Wg 111111  ascr_skin_Wb 11
	0xfc, // ascr_skin_Wb 111111  ascr_Cr 00
	0x03, // ascr_Cr 000000  ascr_Rr 11
	0xff, // ascr_Rr 111111  ascr_Cg 11
	0xe4, // ascr_Cg 111001  ascr_Rg 00
	0x03, // ascr_Rg 000000  ascr_Cb 11
	0xfc, // ascr_Cb 111111  ascr_Rb 00
	0x03, // ascr_Rb 000000  ascr_Mr 11
	0xfc, // ascr_Mr 111111  ascr_Gr 00
	0x00, // ascr_Gr 000000  ascr_Mg 00
	0x03, // ascr_Mg 000000  ascr_Gg 11
	0xff, // ascr_Gg 111111  ascr_Mb 11
	0xfc, // ascr_Mb 111111  ascr_Gb 00
	0x03, // ascr_Gb 000000  ascr_Yr 11
	0xfc, // ascr_Yr 111111  ascr_Br 00
	0x03, // ascr_Br 000000  ascr_Yg 11
	0xfc, // ascr_Yg 111111  ascr_Bg 00
	0x00, // ascr_Bg 000000  ascr_Yb 00
	0x03, // ascr_Yb 000000  ascr_Bb 11
	0xff, // ascr_Bb 111111  ascr_Wr 11
	0xfc, // ascr_Wr 111111  ascr_Kr 00
	0x03, // ascr_Kr 000000  ascr_Wg 11
	0xfc, // ascr_Wg 111111  ascr_Kg 00
	0x03, // ascr_Kg 000000  ascr_Wb 11
	0xfc, // ascr_Wb 111111  ascr_Kb 00
	0x00, // ascr_Kb 000000  reserved 00
	0x0f, // reserved 0000  vsync_mask 1111
	/* end */
};

#endif /* __MDNIE_LITE_TABLE_CH_H */
