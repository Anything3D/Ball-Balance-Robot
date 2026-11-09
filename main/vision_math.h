#pragma once
#include <stdint.h>
#include <stdbool.h>
#define PREVIEW_W 320
#define PREVIEW_H 240
#define PREVIEW_BYTES (PREVIEW_W*PREVIEW_H*2)
typedef struct { int h0,h1,s0,s1,v0,v1,min_area; } color_range_t;
typedef struct { bool found; float x,y; int area; } detection_t;
void rgb565_hsv(uint16_t p,int *h,int *s,int *v);
detection_t detect_ball(const uint8_t *rgb,color_range_t c);
detection_t detect_ball_direct(const uint8_t *fb,int width,int height,color_range_t c);
