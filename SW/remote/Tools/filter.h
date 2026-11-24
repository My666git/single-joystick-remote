#ifndef _FILTER_H_
#define _FILTER_H_

#include "main.h"

#define ADCBUFSIZE 10

typedef struct tagCircleFilterIntBuf {

  uint16_t bmIndex;
  int iBuf[ADCBUFSIZE];
} CircleFilterIntBuf, *pCircleFilterIntBuf;


extern pCircleFilterIntBuf adcValueBuf;

//ADC滤波
int CircleFilter( pCircleFilterIntBuf b, int iNewValue);


#endif






