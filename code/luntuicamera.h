/*
 * luntuicamera.h
 * 图像处理模块
 */

#ifndef LUNTUICAMERA_H_
#define LUNTUICAMERA_H_

#include "zf_common_typedef.h"

#define SEARCH_IMAGE_W   188
#define SEARCH_IMAGE_H   120
#define BLACKPOINT11     50
#define WHITEMAXMUL      13
#define WHITEMINMUL      7
#define REFERENCEROW     5
#define SEARCHRANGE      180
#define STOPROW          20
#define CONTRASTOFFSET   3

extern uint8 reference_point;
extern uint8 reference_col;
extern uint8 white_max_point;
extern uint8 white_min_point;
extern uint8 reference_contrast_ratio;
extern uint8 reference_col_line[SEARCH_IMAGE_H];
extern uint8 remote_distance[SEARCH_IMAGE_W];
extern uint8 left_edge_line[SEARCH_IMAGE_H];
extern uint8 right_edge_line[SEARCH_IMAGE_H];
extern uint32 if_count;
extern uint8 cross_flag;
extern vint16 imggg_error;
extern vint16 imggg_last_error;
extern uint8 huandao_flag_left;
extern uint8 huandao_flag_right;

void get_reference_point(const uint8 *image);
void search_reference_col(const uint8 *image);
void search_line(const uint8 *image);
void cross_analysis(void);
void huandao_analysis(void);

#endif
