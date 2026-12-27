#ifndef __DDS_ENGINE_H
#define __DDS_ENGINE_H

#include"basic_function.h"

#define F_S 48000ULL
#define PHASE_ACC_BITS  32
#define MAX_PHASE_ACC   4294967296ULL
#define WAVE_TABLE_BITS 12
#define ANGLE_TO_PHASE_MUL  11930465UL

u32 DDS_CalcFword(u32 f_out);
void DDS_Update(u32 FWORD,u32 *phase_accumulator);
u16 DDS_GetPhaseIndex(u32 *phase_accumulator,uint32_t pcw);
uint32_t DDS_SetPhase(uint16_t angle);
uint16_t Phase_to_Angle(uint32_t phase);

#endif

