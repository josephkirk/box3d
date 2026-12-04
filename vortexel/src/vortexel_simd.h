// SPDX-FileCopyrightText: 2026 Nguyen Phi Hung
// SPDX-License-Identifier: MIT

#pragma once

#include <stdbool.h>
#include <stdint.h>

bool b3vSimdAvx2Compiled( void );
bool b3vSimdHasAvx2( void );

void b3vSimdMaskWeightRow( uint8_t* cellFlags, float* injectionWeight, const uint8_t* staticFlags,
						   const float* staticBaseWeight, const float* pressure, int32_t count, float invScale,
						   float lowMask, float highMask, uint8_t solidFlag );

void b3vSimdDivergenceRow( float* div, const float* fx, const float* fy, const float* fz, const uint8_t* flags,
						   int32_t count, int32_t fyStride, int32_t fzStride, float invH, uint8_t solidFlag );

void b3vSimdGradientRowX( float* fx, const float* p, const uint8_t* flags, int32_t interiorCount, float invH,
						  uint8_t solidFlag );

void b3vSimdGradientRowStride( float* f, const float* pLo, const float* pHi, const uint8_t* flagsLo,
							   const uint8_t* flagsHi, int32_t count, float invH, uint8_t solidFlag );

void b3vSimdDampInteriorRow( float* f, const uint8_t* flagsLo, const uint8_t* flagsHi, int32_t count, float factor,
							 uint8_t solidFlag );

void b3vSimdGlobalWindInteriorRow( float* f, const float* weightsLo, const float* weightsHi, const uint8_t* flagsLo,
								   const uint8_t* flagsHi, int32_t count, float target, float rateDt, uint8_t solidFlag );

int32_t b3vSimdRelaxRowRedBlack( float* pressure, const float* div, const uint8_t* flags, int32_t rowBase, int32_t xStart,
								 int32_t innerLimit, int32_t nx, int32_t sz, float h2, float relax, uint8_t solidFlag );

void b3vSimdMaskWeightRowAvx2( uint8_t* cellFlags, float* injectionWeight, const uint8_t* staticFlags,
							   const float* staticBaseWeight, const float* pressure, int32_t count, float invScale,
							   float lowMask, float highMask, uint8_t solidFlag );

void b3vSimdDivergenceRowAvx2( float* div, const float* fx, const float* fy, const float* fz, const uint8_t* flags,
							   int32_t count, int32_t fyStride, int32_t fzStride, float invH, uint8_t solidFlag );

void b3vSimdGradientRowXAvx2( float* fx, const float* p, const uint8_t* flags, int32_t interiorCount, float invH,
							  uint8_t solidFlag );

void b3vSimdGradientRowStrideAvx2( float* f, const float* pLo, const float* pHi, const uint8_t* flagsLo,
								   const uint8_t* flagsHi, int32_t count, float invH, uint8_t solidFlag );

void b3vSimdDampInteriorRowAvx2( float* f, const uint8_t* flagsLo, const uint8_t* flagsHi, int32_t count, float factor,
								 uint8_t solidFlag );

void b3vSimdGlobalWindInteriorRowAvx2( float* f, const float* weightsLo, const float* weightsHi, const uint8_t* flagsLo,
									   const uint8_t* flagsHi, int32_t count, float target, float rateDt,
									   uint8_t solidFlag );

int32_t b3vSimdRelaxRowRedBlackAvx2( float* pressure, const float* div, const uint8_t* flags, int32_t rowBase,
									 int32_t xStart, int32_t innerLimit, int32_t nx, int32_t sz, float h2, float relax,
									 uint8_t solidFlag );
