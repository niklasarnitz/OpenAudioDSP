/*
    ____                  __   ______ ___
   / __ \                 \ \ / /___ \__ \
  | |  | |_ __   ___ _ __  \ V /  __) | ) |
  | |  | | '_ \ / _ \ '_ \  > <  |__ < / /
  | |__| | |_) |  __/ | | |/ . \ ___) / /_
   \____/| .__/ \___|_| |_/_/ \_\____/____|
         | |
         |_|

  OpenX32 - The OpenSource Operating System for the Behringer X32 Audio Mixing Console
  Copyright 2025 OpenMixerProject
  https://github.com/OpenMixerProject/OpenX32

  This program is free software; you can redistribute it and/or
  modify it under the terms of the GNU General Public License
  version 3 as published by the Free Software Foundation.

  This program is distributed in the hope that it will be useful,
  but WITHOUT ANY WARRANTY; without even the implied warranty of
  MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
  GNU General Public License for more details.
*/

#include "audio.h"
#include "audio_io.h"
#include "channel_eq1084.h"
#include "channel_eqp1a.h"
#include "fx.h"
#include "openaudiodsp/compressor.h"
#include "openaudiodsp/dbx160.h"
#include "openaudiodsp/eq.h"
#include "openaudiodsp/fader.h"
#include "openaudiodsp/gate.h"

#if SAMPLES_IN_BUFFER != OPENAUDIODSP_COMPRESSOR_BLOCK_SAMPLES
#error "The compressor batch must use the target's audio block size"
#endif

#if SAMPLES_IN_BUFFER != OPENAUDIODSP_DBX160_BLOCK_SAMPLES
#error "The 160 compressor batch must use the target's audio block size"
#endif

#if SAMPLES_IN_BUFFER != OPENAUDIODSP_EQ_BLOCK_SAMPLES
#error "The EQ batch must use the target's audio block size"
#endif

#if SAMPLES_IN_BUFFER != OPENAUDIODSP_FADER_BLOCK_SAMPLES
#error "The fader batch must use the target's audio block size"
#endif

#if SAMPLES_IN_BUFFER != OPENAUDIODSP_GATE_BLOCK_SAMPLES
#error "The gate batch must use the target's audio block size"
#endif

#if DEBUG_COUNT_CYCLES_DETAIL
#include <cycle_count.h>
#endif


/*
	Used Audio-Mapping:
	========================
	SPORT0A   -> TDM OUT0
	SPORT0B   -> TDM OUT1
	SPORT2A   -> TDM OUT2
	SPORT2B   -> TDM OUT3
	SPORT4A   -> TDM OUTAUX
	SPORT4B   -> TDM FX OUT0 DSP2
	SPORT6A   -> TDM FX OUT1 DSP2
	SPORT6B   -> TDM REC OUT DSP2

	TDM IN0   -> SPORT1A
	TDM IN1   -> SPORT1B
	TDM IN2   -> SPORT3A
	TDM IN3   -> SPORT3B
	TDM INAUX -> SPORT5A
	TDM FX IN0-> SPORT5B
	TDM FX IN1-> SPORT7A
	TDM PLAY IN-> SPORT7B

	dspCh mapping:
	========================
*/

#pragma optimize_for_speed  // global switch

volatile bool audioReady = false;
volatile bool audioProcess = false;
volatile bool audioGlitchDetected = false;

// delay-lines in the external SDRAM
float (*delayLineInput)[SAMPLES_IN_DELAYLINE] = (float (*)[SAMPLES_IN_DELAYLINE])((void*)SDRAM_AUDIO_START);

int delayLineHeadInput;
int delayLineTailOffsetInput[MAX_CHAN_FPGA]; // offset = (delayMs * sampleRate / 1000)


// delay-lines in the external SDRAM
float (*delayLineOutput)[SAMPLES_IN_DELAYLINE] = (float (*)[SAMPLES_IN_DELAYLINE])((void*)(SDRAM_AUDIO_START + (MAX_CHAN_FPGA * SAMPLES_IN_DELAYLINE * sizeof(float))));

int delayLineHeadOutput;
int delayLineTailOffsetOutput[MAX_CHAN_FPGA]; // offset = (delayMs * sampleRate / 1000)

#pragma align 8
float delayReadBuffer[MAX_CHAN_FPGA][SAMPLES_IN_BUFFER];

// SHARC SIMD accesses to SDRAM transfer only the PEx word. Keep every copy scalar.
#pragma inline
static void sdramCopy(float* restrict dst, const float* restrict src, int count)
{
	#pragma no_vectorization
	for (int i = 0; i < count; ++i) {
		dst[i] = src[i];
	}
}

#pragma align 8 // align for 2 floats
float audioBuffer[5][1 + MAX_CHAN_FPGA + MAX_DSP2_FXRETURN + MAX_MIXBUS + MAX_DSP2_FXINSERT + MAX_MATRIX + MAX_MAIN + MAX_DSP2_AUX + MAX_MONITOR][SAMPLES_IN_BUFFER]; // audioBuffer[TAPPOINT][CHANNEL][SAMPLE]

//#pragma align 8 // align for 2 floats
//#pragma section("seg_pmda")
//float pm mixbusAcc[ACTIVE_MIX_BUSSES][SAMPLES_IN_BUFFER];


void audioInit(void) {
	// initialize variables
	dsp.monitorChannelTapPoint = TAP_PRE_FADER;
	dsp.monitorMatrixTapPoint = TAP_INPUT; // TODO: set to TAP_PRE_FADER when EQ and dynamics are working on MixBus
	dsp.monitorMainTapPoint = TAP_POST_FADER;
	dsp.monitorVolume = 1.0f;

	memset(dsp.eqActive, 0, sizeof(dsp.eqActive));

/*
	// initialize memories
	memset(dsp.lowcutStatesInput, 0, sizeof(dsp.lowcutStatesInput));
	memset(dsp.lowcutStatesOutput, 0, sizeof(dsp.lowcutStatesOutput));
	memset(dsp.peqStates, 0, sizeof(dsp.peqStates));
	memset(audioBuffer, 0, sizeof(audioBuffer));
*/

	#if DEBUG_DISABLE_INTPUTDELAY == 0
		delayLineHeadInput = 0;
		delayLineHeadOutput = 0;
	#endif
}

void audioSmoothVolume(void) {
	// this function smoothes the set audio-volume for a nice user-experience. It is called every 333�s
	// out = (volumeSet - volume) * coeff + volume

	// smooth audio-volume for individual channels and FX-returns
	/*
	vecvsubf(&dsp.channelVolumeSet[0], &dsp.channelVolume[0], &audioTempBufferChanA[0], MAX_CHAN_FPGA + MAX_DSP2_FXRETURN + ACTIVE_MIX_BUSSES); // temp = (volumeSet - volume)
	vecsmltf(&audioTempBufferChanA[0], audioVolumeSmootherCoeff, &audioTempBufferChanA[0], MAX_CHAN_FPGA + MAX_DSP2_FXRETURN + ACTIVE_MIX_BUSSES); // temp = temp * coeff
	vecvaddf(&dsp.channelVolume[0], &audioTempBufferChanA[0], &dsp.channelVolume[0], MAX_CHAN_FPGA + MAX_DSP2_FXRETURN + ACTIVE_MIX_BUSSES); // volume = volume + temp
	*/
	faderSmoothGains(dsp.channelVolume, dsp.channelVolumeSet,
		MAX_CHAN_FPGA + MAX_DSP2_FXRETURN + ACTIVE_MIX_BUSSES, audioVolumeSmootherCoeff);

	// smooth audio-volume for mains
	/*
	vecvsubf(&dsp.mainVolumeSet[0], &dsp.mainVolume[0], &audioTempBufferChanA[0], 3); // temp = (volumeSet - volume)
	vecsmltf(&audioTempBufferChanA[0], audioVolumeSmootherCoeff, &audioTempBufferChanA[0], 3); // temp = temp * coeff
	vecvaddf(&dsp.mainVolume[0], &audioTempBufferChanA[0], &dsp.mainVolume[0], 3); // volume = volume + temp
	*/

	faderSmoothGains(dsp.mainVolume, dsp.mainVolumeSet, MAX_MAIN, audioVolumeSmootherCoeff);
}

#pragma optimize_for_speed
void audioProcessData(void)
{
	audioProcess = true;

#if DEBUG_COUNT_CYCLES_DETAIL
	cycle_t cycletemp;
	cycle_t cycletemp_mb;

	START_CYCLE_COUNT(cycletemp);
#endif

	int bufferSampleIndex;
	int bufferTdmIndex;
	int dspCh;
	int bufferIndex;
	int sampleOffset;
	int tdmOffset;
	int tdmBufferOffset;

	// switch buffer every ISR
	int audioBufferOffset = bufferSwitch ? 0 : BUFFER_SIZE;

#if DEBUG_COUNT_CYCLES_DETAIL
	STOP_CYCLE_COUNT(cyclemap[21], cycletemp);
#endif

#if DEBUG_COUNT_CYCLES_DETAIL
	START_CYCLE_COUNT(cycletemp);
#endif
	audioSmoothVolume();
#if DEBUG_COUNT_CYCLES_DETAIL
	STOP_CYCLE_COUNT(cyclemap[22], cycletemp);
#endif

	//  ____        _          ___                   _
	// |  _ \  __ _| |_ __ _  |_ _|_ __  _ __  _   _| |_
	// | | | |/ _` | __/ _` |  | || '_ \| '_ \| | | | __|
	// | |_| | (_| | || (_| |  | || | | | |_) | |_| | |_
	// |____/ \__,_|\__\__,_| |___|_| |_| .__/ \__,_|\__|
	//                                  |_|
	// copy channels from FPGA and convert it to float

#if DEBUG_COUNT_CYCLES_DETAIL
	START_CYCLE_COUNT(cycletemp);
#endif

	/* produces more code, is a ~200 Cycles faster */
//	#pragma loop_count(5) // TDM_INPUTS_FPGA
//	for (int i_tdm = 0; i_tdm < TDM_INPUTS_FPGA; i_tdm++)
//	{
//	    int chBase = i_tdm * CHANNELS_PER_TDM;
//	    int rxBase = (BUFFER_COUNT * BUFFER_SIZE * i_tdm) + audioBufferOffset;
//
//	    #pragma loop_count(CHANNELS_PER_TDM)
//	    for (int i_ch = 0; i_ch < CHANNELS_PER_TDM; i_ch++)
//	    {
//	        int*   src = &audioRxBuf[rxBase + i_ch];
//	        float* dst = &audioBuffer[TAP_INPUT][DSP_BUF_IDX_DSPCHANNEL + chBase + i_ch][0];
//
//	        // Stride-Access from src to dst
//	        #pragma loop_count(SAMPLES_IN_BUFFER)
//	        for (int s = 0; s < SAMPLES_IN_BUFFER; s++)
//	        {
//	            dst[s] = (float)src[s * CHANNELS_PER_TDM];
//	        }
//	    }
//	}

	/* produces less code, is a ~200 Cycles slower */
	for (int i_tdm = 0; i_tdm < TDM_INPUTS_FPGA; i_tdm++)
	{
	    int chBase = i_tdm * CHANNELS_PER_TDM;
	    int rxBase = (BUFFER_COUNT * BUFFER_SIZE * i_tdm) + audioBufferOffset;

	    // Basis-Pointer auf den Start des aktuellen TDM-Blocks im SPORT-Buffer
	    int* src = &audioRxBuf[rxBase];

	    // Pointer f�r alle 8 Kan�le dieses TDMs vorab berechnen
	    float* dst0 = &audioBuffer[TAP_INPUT][DSP_BUF_IDX_DSPCHANNEL + chBase + 0][0];
	    float* dst1 = &audioBuffer[TAP_INPUT][DSP_BUF_IDX_DSPCHANNEL + chBase + 1][0];
	    float* dst2 = &audioBuffer[TAP_INPUT][DSP_BUF_IDX_DSPCHANNEL + chBase + 2][0];
	    float* dst3 = &audioBuffer[TAP_INPUT][DSP_BUF_IDX_DSPCHANNEL + chBase + 3][0];
	    float* dst4 = &audioBuffer[TAP_INPUT][DSP_BUF_IDX_DSPCHANNEL + chBase + 4][0];
	    float* dst5 = &audioBuffer[TAP_INPUT][DSP_BUF_IDX_DSPCHANNEL + chBase + 5][0];
	    float* dst6 = &audioBuffer[TAP_INPUT][DSP_BUF_IDX_DSPCHANNEL + chBase + 6][0];
	    float* dst7 = &audioBuffer[TAP_INPUT][DSP_BUF_IDX_DSPCHANNEL + chBase + 7][0];

	    float* trim0 = &dsp_settings.trim_pu[chBase + 0];
	    float* trim1 = &dsp_settings.trim_pu[chBase + 1];
	    float* trim2 = &dsp_settings.trim_pu[chBase + 2];
	    float* trim3 = &dsp_settings.trim_pu[chBase + 3];
	    float* trim4 = &dsp_settings.trim_pu[chBase + 4];
	    float* trim5 = &dsp_settings.trim_pu[chBase + 5];
	    float* trim6 = &dsp_settings.trim_pu[chBase + 6];
	    float* trim7 = &dsp_settings.trim_pu[chBase + 7];

	    #pragma loop_count(SAMPLES_IN_BUFFER) // 16
	    #pragma vector_for
	    for (int s = 0; s < SAMPLES_IN_BUFFER; s++)
	    {
	        // Innerhalb eines Samples s liegen alle 8 Kan�le exakt hintereinander im TDM-Stream!
	        *dst0++ = (float)src[0] * *trim0;
	        *dst1++ = (float)src[1] * *trim1;
	        *dst2++ = (float)src[2] * *trim2;
	        *dst3++ = (float)src[3] * *trim3;
	        *dst4++ = (float)src[4] * *trim4;
	        *dst5++ = (float)src[5] * *trim5;
	        *dst6++ = (float)src[6] * *trim6;
	        *dst7++ = (float)src[7] * *trim7;

	        // Weiterspringen zum n�chsten kompletten TDM-Frame (n�chstes Sample)
	        src += CHANNELS_PER_TDM;
	    }
	}


	// copy channels from DSP2 without conversion
	static const int dsp2DstIdx[TDM_INPUTS_DSP2] = {
	    DSP_BUF_IDX_DSP2_FXRET,
	    DSP_BUF_IDX_DSP2_FXINS,
	    DSP_BUF_IDX_DSP2_AUX
	};

	#pragma loop_count(TDM_INPUTS_DSP2)
	for (int i_tdm = 0; i_tdm < TDM_INPUTS_DSP2; i_tdm++) {
	    int rxBase = (BUFFER_COUNT * BUFFER_SIZE * (TDM_INPUTS_FPGA + i_tdm)) + audioBufferOffset;
	    int dstBase = dsp2DstIdx[i_tdm];

	    #pragma loop_count(CHANNELS_PER_TDM)
	    for (int i_ch = 0; i_ch < CHANNELS_PER_TDM; i_ch++) {
	        float* dst = &audioBuffer[TAP_INPUT][dstBase + i_ch][0];

	        #pragma loop_count(SAMPLES_IN_BUFFER)
	        for (int s = 0; s < SAMPLES_IN_BUFFER; s++) {
	            dst[s] = *(float*)&audioRxBuf[rxBase + s * CHANNELS_PER_TDM + i_ch];
	        }
	    }
	}

#if DEBUG_COUNT_CYCLES_DETAIL
	STOP_CYCLE_COUNT(cyclemap[1], cycletemp);
#endif

	//   ____ _   _    _    _   _ _   _ _____ _     ____ _____ ____  ___ ____
	//  / ___| | | |  / \  | \ | | \ | | ____| |   / ___|_   _|  _ \|_ _|  _ \
	// | |   | |_| | / _ \ |  \| |  \| |  _| | |   \___ \ | | | |_) || || |_) |
	// | |___|  _  |/ ___ \| |\  | |\  | |___| |___ ___) || | |  _ < | ||  __/
	//  \____|_| |_/_/   \_\_| \_|_| \_|_____|_____|____/ |_| |_| \_\___|_|
	// process the audio data per channel

/*
	              32 Channels from FPGA              8 AUX + 8 FX-Ret from DSP2
	=========================================================================	-> TAP_INPUT
	            (MAX_CHANNEL_FULLFEATURED)          |    (AUX + FX Return)
	  -------------------\/--------------------------------------\/---------
	                    GATE                        |          bypass
	  -------------------\/--------------------------------------\/---------	-> TAP_PRE_EQ
	                     EQ                         |            EQ
	  -------------------\/--------------------------------------\/---------	-> TAP_POST_EQ
	                  DYNAMICS                      |          bypass
	  -------------------\/--------------------------------------\/---------	-> TAP_PRE_FADER
	                                CHANNELFADER
	  -----------------------------------\/---------------------------------	-> TAP_POST_FADER

*/

	// ========================================================
	// used SIMD-functions:
	// vecvaddf(input_a[], input_b[], output[], sampleCount)
	// vecvsubf(input_a[], input_b[], output[], sampleCount)
	// vecvmltf(input_a[], input_b[], output[], sampleCount)
	// vecsmltf(input_a[], scalar, output[], sampleCount)




	//  ___                   _     ____       _                  __  ____             _   _
	// |_ _|_ __  _ __  _   _| |_  |  _ \  ___| | __ _ _   _     / / |  _ \ ___  _   _| |_(_)_ __   __ _
	//  | || '_ \| '_ \| | | | __| | | | |/ _ \ |/ _` | | | |   / /  | |_) / _ \| | | | __| | '_ \ / _` |
	//  | || | | | |_) | |_| | |_  | |_| |  __/ | (_| | |_| |  / /   |  _ < (_) | |_| | |_| | | | | (_| |
	// |___|_| |_| .__/ \__,_|\__| |____/ \___|_|\__,_|\__, | /_/    |_| \_\___/ \__,_|\__|_|_| |_|\__, |
	//           |_|                                   |___/                                       |___/
	#if DEBUG_COUNT_CYCLES_DETAIL
	START_CYCLE_COUNT(cycletemp);
	#endif

	// write to SDRAM
	int wrapPoint = SAMPLES_IN_DELAYLINE - delayLineHeadInput;
	#pragma loop_count(MAX_CHAN_FPGA)
	for (int i_ch = 0; i_ch < MAX_CHAN_FPGA; i_ch++)
	{


		float* src = dsp.inputSourcePtr[i_ch];
		float* dst = &delayLineInput[i_ch][delayLineHeadInput];

		if (wrapPoint >= SAMPLES_IN_BUFFER) {
			sdramCopy(dst, src, SAMPLES_IN_BUFFER);
		} else {
			sdramCopy(dst, src, wrapPoint);
			sdramCopy(&delayLineInput[i_ch][0], src + wrapPoint, SAMPLES_IN_BUFFER - wrapPoint);
		}
	}
	// update head only once
	delayLineHeadInput += SAMPLES_IN_BUFFER;
	if (delayLineHeadInput >= SAMPLES_IN_DELAYLINE) {
		delayLineHeadInput -= SAMPLES_IN_DELAYLINE;
	}

	// read from SDRAM
	#pragma loop_count(MAX_CHAN_FPGA)
	for (int i_ch = 0; i_ch < MAX_CHAN_FPGA; i_ch++) {
		int tail = delayLineHeadInput - SAMPLES_IN_BUFFER - delayLineTailOffsetInput[i_ch];
		if (tail < 0) {
			tail += SAMPLES_IN_DELAYLINE;
		}

		float* dst = &audioBuffer[TAP_PRE_EQ][DSP_BUF_IDX_DSPCHANNEL + i_ch][0];
		int readWrap = SAMPLES_IN_DELAYLINE - tail;

		if (readWrap >= SAMPLES_IN_BUFFER) {
			sdramCopy(dst, &delayLineInput[i_ch][tail], SAMPLES_IN_BUFFER);
		} else {
			sdramCopy(dst, &delayLineInput[i_ch][tail], readWrap);
			sdramCopy(dst + readWrap, &delayLineInput[i_ch][0], SAMPLES_IN_BUFFER - readWrap);
		}
	}
#if DEBUG_COUNT_CYCLES_DETAIL
	STOP_CYCLE_COUNT(cyclemap[2], cycletemp);
#endif




	#if DEBUG_COUNT_CYCLES_DETAIL
	START_CYCLE_COUNT(cycletemp);
	#endif

	//				  _                            _
	//				 | |    _____      _____ _   _| |_
	//				 | |   / _ \ \ /\ / / __| | | | __|
	//				 | |__| (_) \ V  V / (__| |_| | |_
	//				 |_____\___/ \_/\_/ \___|\__,_|\__|
	//
	// Single-Pole LOW-CUT: output = coeff * (zoutput + input - zinput)
	#pragma loop_count(MAX_CHAN_FULLFEATURED)
	for (int i_ch = 0; i_ch < MAX_CHAN_FULLFEATURED; i_ch++)
	{
		if (!dsp.lowcutEnable[i_ch])
		{
			continue;
		}

		float* buf    = &audioBuffer[TAP_PRE_EQ][DSP_BUF_IDX_DSPCHANNEL + i_ch][0];
		float  coeff  = dsp.lowcutCoeff[i_ch];
		float  zinput = dsp.lowcutStatesInput[i_ch];
		float  zout   = dsp.lowcutStatesOutput[i_ch];

		// optimized loop for SHARC-pipeline
		#pragma loop_count(SAMPLES_IN_BUFFER)
		for (int s = 0; s < SAMPLES_IN_BUFFER; s++) {
			float in  = buf[s];
			float out = coeff * (zout + in - zinput);
			buf[s]    = out;
			zinput    = in;
			zout      = out;
		}

		dsp.lowcutStatesInput[i_ch]  = zinput; // zinput = input
		dsp.lowcutStatesOutput[i_ch] = zout; // zoutput = output
	}
#if DEBUG_COUNT_CYCLES_DETAIL
	STOP_CYCLE_COUNT(cyclemap[3], cycletemp);
#endif




	#if USE_HIGHCUT == 1
	//                _   _ _       _      ____      _
	//               | | | (_) __ _| |__  / ___|   _| |_
	//               | |_| | |/ _` | '_ \| |  | | | | __|
	//               |  _  | | (_| | | | | |__| |_| | |_
	//               |_| |_|_|\__, |_| |_|\____\__,_|\__|
	//                        |___/

	// Single-Pole HIGH-CUT: output = zoutput + coeff * (input - zoutput)
	#pragma loop_count(MAX_CHAN_FULLFEATURED)
	for (int i_ch = 0; i_ch < MAX_CHAN_FULLFEATURED; i_ch++) {
		float* buf    = &audioBuffer[TAP_PRE_EQ][DSP_BUF_IDX_DSPCHANNEL + i_ch][0];
		float  coeff  = dsp.highcutCoeff[i_ch];
		float  zout   = dsp.highcutStates[i_ch];

		// optimized loop for SHARC-pipeline
		#pragma loop_count(SAMPLES_IN_BUFFER)
		for (int s = 0; s < SAMPLES_IN_BUFFER; s++) {
			float in  = buf[s];
			float out = zout + coeff * (in - zout);
			buf[s]    = out;
			zout      = out;
		}
		dsp.highcutStates[i_ch] = zout; // zoutput = output
	}
	#endif




	#if DEBUG_COUNT_CYCLES_DETAIL
	START_CYCLE_COUNT(cycletemp);
	#endif
	//				  _   _       _                      _
	//				 | \ | | ___ (_)___  ___  __ _  __ _| |_ ___
	//				 |  \| |/ _ \| / __|/ _ \/ _` |/ _` | __/ _ \
	//				 | |\  | (_) | \__ \  __/ (_| | (_| | ||  __/
	//				 |_| \_|\___/|_|___/\___|\__, |\__,_|\__\___|
	//				                         |___/
	gateProcessBatch(&audioBuffer[TAP_PRE_EQ][DSP_BUF_IDX_DSPCHANNEL],
		dsp.dspChannelGate, dsp.gateState, MAX_CHAN_FULLFEATURED);
#if DEBUG_COUNT_CYCLES_DETAIL
	STOP_CYCLE_COUNT(cyclemap[4], cycletemp);
#endif




	#if DEBUG_COUNT_CYCLES_DETAIL
	START_CYCLE_COUNT(cycletemp);
	#endif
	//				  _____                  _ _
	//				 | ____|__ _ _   _  __ _| (_)_______ _ __
	//				 |  _| / _` | | | |/ _` | | |_  / _ \ '__|
	//				 | |__| (_| | |_| | (_| | | |/ /  __/ |
	//				 |_____\__, |\__,_|\__,_|_|_/___\___|_|
	//				          |_|

	// Hardware-Accelerated Biquad-Filter
	// copy PRE_EQ-Tap to POST_EQ-TAP
	memcpy(&audioBuffer[TAP_POST_EQ][DSP_BUF_IDX_DSPCHANNEL][0], &audioBuffer[TAP_PRE_EQ][DSP_BUF_IDX_DSPCHANNEL][0], (CHANNELS_WITH_4BD_EQ - MAX_MAIN) * SAMPLES_IN_BUFFER * sizeof(float));

	eqProcessBatch(&audioBuffer[TAP_POST_EQ][DSP_BUF_IDX_DSPCHANNEL], dsp.eqActive,
		&dsp.peqCoeffs_4BD_EQ[0][0], &dsp.peqStates_4BD_EQ[0][0],
		CHANNELS_WITH_4BD_EQ - MAX_MAIN, EQ_4BD_BANDS);
	channelEq1084Process(&audioBuffer[TAP_POST_EQ][DSP_BUF_IDX_DSPCHANNEL]);
	channelEqp1aProcess(&audioBuffer[TAP_POST_EQ][DSP_BUF_IDX_DSPCHANNEL]);
#if DEBUG_COUNT_CYCLES_DETAIL
	STOP_CYCLE_COUNT(cyclemap[5], cycletemp);
#endif




#if DEBUG_COUNT_CYCLES_DETAIL
	START_CYCLE_COUNT(cycletemp);
#endif
	//				  ____                              _
	//				 |  _ \ _   _ _ __   __ _ _ __ ___ (_) ___ ___
	//				 | | | | | | | '_ \ / _` | '_ ` _ \| |/ __/ __|
	//				 | |_| | |_| | | | | (_| | | | | | | | (__\__ \
	//				 |____/ \__, |_| |_|\__,_|_| |_| |_|_|\___|___/
	//				        |___/
	compressorProcessBatch(&audioBuffer[TAP_POST_EQ][DSP_BUF_IDX_DSPCHANNEL],
		&audioBuffer[TAP_PRE_FADER][DSP_BUF_IDX_DSPCHANNEL],
		dsp.dspChannelCompressor, dsp.compressorState, dsp.compressorMode,
		MAX_CHAN_FULLFEATURED, INT32_TO_FLOAT_NORM);
	// "160" compressor mode: the stock batch skips these channels, this one writes post-EQ -> pre-fader
	dbx160ProcessBatch(&audioBuffer[TAP_POST_EQ][DSP_BUF_IDX_DSPCHANNEL],
		&audioBuffer[TAP_PRE_FADER][DSP_BUF_IDX_DSPCHANNEL],
		dsp.dspChannelDbx160, dsp.dbx160State, dsp.dbx160Channels, dsp.dbx160ChannelCount);

    // bypass: channels that don't have full-featured processing
    int bypassStart = DSP_BUF_IDX_DSPCHANNEL + MAX_CHAN_FULLFEATURED;
    int bypassCount = MAX_CHAN_FPGA + MAX_DSP2_FXRETURN - MAX_CHAN_FULLFEATURED;

    memcpy(&audioBuffer[TAP_PRE_FADER][bypassStart][0], &audioBuffer[TAP_POST_EQ] [bypassStart][0], bypassCount * SAMPLES_IN_BUFFER * sizeof(float));

	#if DEBUG_COUNT_CYCLES_DETAIL
    STOP_CYCLE_COUNT(cyclemap[6], cycletemp);
	#endif


	#if DEBUG_COUNT_CYCLES_DETAIL
	START_CYCLE_COUNT(cycletemp);
	#endif

	// copy data for DSP2-FX-Return-Channels from TAP_INPUT to TAP_PRE_FADER without processing. All other DSP2-channel have no volume-control yet
	memcpy(&audioBuffer[TAP_PRE_FADER][DSP_BUF_IDX_DSP2_FXRET][0], &audioBuffer[TAP_INPUT][DSP_BUF_IDX_DSP2_FXRET][0], MAX_DSP2_FXRETURN * SAMPLES_IN_BUFFER * sizeof(float));

#if DEBUG_COUNT_CYCLES_DETAIL
    STOP_CYCLE_COUNT(cyclemap[27], cycletemp);
#endif


	//   ____ _                            _   _____         _
	//  / ___| |__   __ _ _ __  _ __   ___| | |  ___|_ _  __| | ___ _ __
	// | |   | '_ \ / _` | '_ \| '_ \ / _ \ | | |_ / _` |/ _` |/ _ \ '__|
	// | |___| | | | (_| | | | | | | |  __/ | |  _| (_| | (_| |  __/ |
	//  \____|_| |_|\__,_|_| |_|_| |_|\___|_| |_|  \__,_|\__,_|\___|_|
	// calculate channel volume
	// --------------------------------------------------------

	#if DEBUG_COUNT_CYCLES_DETAIL
	START_CYCLE_COUNT(cycletemp);
	#endif

	faderProcessBatch(&audioBuffer[TAP_PRE_FADER][DSP_BUF_IDX_DSPCHANNEL],
		&audioBuffer[TAP_POST_FADER][DSP_BUF_IDX_DSPCHANNEL],
		dsp.channelVolume, MAX_CHAN_FPGA + MAX_DSP2_FXRETURN);
	#if DEBUG_COUNT_CYCLES_DETAIL
	STOP_CYCLE_COUNT(cyclemap[7], cycletemp);
	#endif




	#if DEBUG_COUNT_CYCLES_DETAIL
	START_CYCLE_COUNT(cycletemp);
	#endif

	//				  __  __ _____  ______  _   _ ____
	//				 |  \/  |_ _\ \/ / __ )| | | / ___|
	//				 | |\/| || | \  /|  _ \| | | \___ \
	//				 | |  | || | /  \| |_) | |_| |___) |
	//				 |_|  |_|___/_/\_\____/ \___/|____/
	// calculate mixbus


	// Accumulate all channels
	#if DEBUG_COUNT_CYCLES_DETAIL
	START_CYCLE_COUNT(cycletemp_mb);
	#endif

	// clear the mixbus accumulators
	memset(&audioBuffer[TAP_INPUT][DSP_BUF_IDX_MIXBUS][0], 0, ACTIVE_MIX_BUSSES * SAMPLES_IN_BUFFER * sizeof(float));


	#pragma loop_count(48) // MAX_CHAN_FPGA + MAX_DSP2_FXRETURN
	for (int i_ch = 0; i_ch < (MAX_CHAN_FPGA + MAX_DSP2_FXRETURN); i_ch++)
	{
		float* restrict src = &audioBuffer[TAP_PRE_FADER][DSP_BUF_IDX_DSPCHANNEL + i_ch][0];

		// 16 Busse aufgeteilt in 4er-Bl�cke (16 / 4 = genau 4 Durchl�ufe)
		// Wir teilen dem Compiler mit, dass die Schleife exakt 4x l�uft (min, max, modulo)
		#pragma loop_count(4, 4, 4)
		for (int i_bus = 0; i_bus < ACTIVE_MIX_BUSSES ; i_bus += 4)
		{
			// Gains f�r 4 Busse gleichzeitig laden
			float g0 = dsp.channelSendMixbusVolume[i_bus+0][i_ch];
			float g1 = dsp.channelSendMixbusVolume[i_bus+1][i_ch];
			float g2 = dsp.channelSendMixbusVolume[i_bus+2][i_ch];
			float g3 = dsp.channelSendMixbusVolume[i_bus+3][i_ch];

			// Pointer f�r 4 Busse aufsetzen
			float* restrict acc0 = &audioBuffer[TAP_INPUT][DSP_BUF_IDX_MIXBUS + i_bus + 0][0];
			float* restrict acc1 = &audioBuffer[TAP_INPUT][DSP_BUF_IDX_MIXBUS + i_bus + 1][0];
			float* restrict acc2 = &audioBuffer[TAP_INPUT][DSP_BUF_IDX_MIXBUS + i_bus + 2][0];
			float* restrict acc3 = &audioBuffer[TAP_INPUT][DSP_BUF_IDX_MIXBUS + i_bus + 3][0];

			#pragma no_alias
			#pragma vector_for
			#pragma loop_count(SAMPLES_IN_BUFFER)
			for (int s = 0; s < SAMPLES_IN_BUFFER; s++)
			{
				// OPTIMIERUNG: Das Sample nur EINMAL aus dem Speicher holen!
				float in_sample = src[s];

				// Auf 4 Busse gleichzeitig aufaddieren
				acc0[s] += g0 * in_sample;
				acc1[s] += g1 * in_sample;
				acc2[s] += g2 * in_sample;
				acc3[s] += g3 * in_sample;
			}
		}
	}
	#if DEBUG_COUNT_CYCLES_DETAIL
	STOP_CYCLE_COUNT(cyclemap[18], cycletemp_mb);
	#endif


	#if DEBUG_COUNT_CYCLES_DETAIL
	START_CYCLE_COUNT(cycletemp_mb);
	#endif
	// volume-control of the mixbus-channels

	faderProcessBatch(&audioBuffer[TAP_INPUT][DSP_BUF_IDX_MIXBUS],
		&audioBuffer[TAP_POST_FADER][DSP_BUF_IDX_MIXBUS],
		&dsp.channelVolume[MAX_CHAN_FPGA + MAX_DSP2_FXRETURN], ACTIVE_MIX_BUSSES);

	#if DEBUG_COUNT_CYCLES_DETAIL
	STOP_CYCLE_COUNT(cyclemap[20], cycletemp_mb);
	#endif

	#if DEBUG_COUNT_CYCLES_DETAIL
	STOP_CYCLE_COUNT(cyclemap[8], cycletemp); // Mixbus
	#endif

	//				  __  __       _              ___        _
	//				 |  \/  | __ _(_)_ __        / _ \ _   _| |_
	//				 | |\/| |/ _` | | '_ \ _____| | | | | | | __|
	//				 | |  | | (_| | | | | |_____| |_| | |_| | |_
	//				 |_|  |_|\__,_|_|_| |_|      \___/ \__,_|\__|
	// calculate summarized main left, right and sub. Source: 40 Channels from FPGA, 24 Channels from DSP2, 16 Channels Mixbus

#if DEBUG_COUNT_CYCLES_DETAIL
	START_CYCLE_COUNT(cycletemp);
#endif

	#pragma loop_count(SAMPLES_IN_BUFFER)
	for (int s = 0; s < SAMPLES_IN_BUFFER; s++)
	{
		float sumL = 0;
		float sumR = 0;
		float sumS = 0;

		#pragma no_alias
		#pragma loop_count(64)  // MAX_CHAN_FPGA + MAX_DSP2_FXRETURN + ACTIVE_MIX_BUSSES
		for (int i_ch = 0; i_ch < (MAX_CHAN_FPGA + MAX_DSP2_FXRETURN + ACTIVE_MIX_BUSSES); i_ch++)
		{
			float src = audioBuffer[TAP_POST_FADER][DSP_BUF_IDX_DSPCHANNEL + i_ch][s];
			sumL += src * dsp.channelSendMainLeftVolume[i_ch];
			sumR += src * dsp.channelSendMainRightVolume[i_ch];
			sumS += src * dsp.channelSendMainSubVolume[i_ch];
		}

		audioBuffer[TAP_INPUT][DSP_BUF_IDX_MAINLEFT][s]  = sumL;
		audioBuffer[TAP_INPUT][DSP_BUF_IDX_MAINRIGHT][s] = sumR;
		audioBuffer[TAP_INPUT][DSP_BUF_IDX_MAINSUB][s]   = sumS;
	}

#if DEBUG_COUNT_CYCLES_DETAIL
	STOP_CYCLE_COUNT(cyclemap[9], cycletemp);
#endif




	//	 __  __       _             _______  __  _____                  _ _
	//	|  \/  | __ _(_)_ __    _  |  ___\ \/ / | ____|__ _ _   _  __ _| (_)_______ _ __
	//	| |\/| |/ _` | | '_ \ _| |_| |_   \  /  |  _| / _` | | | |/ _` | | |_  / _ \ '__|
	//	| |  | | (_| | | | | |_   _|  _|  /  \  | |__| (_| | |_| | (_| | | |/ /  __/ |
	//	|_|  |_|\__,_|_|_| |_| |_| |_|   /_/\_\ |_____\__, |\__,_|\__,_|_|_/___\___|_|
	//	                                                 |_|
	// Hardware-Accelerated Biquad-Filter for the Main-Channels Left/Right/Sub
	// copy samples into new array

	#if DEBUG_DISABLE_EQMAIN == 0
#if DEBUG_COUNT_CYCLES_DETAIL
	START_CYCLE_COUNT(cycletemp);
#endif
	// copy INPUT-Tap to POST_EQ-TAP
	memcpy(&audioBuffer[TAP_POST_EQ][DSP_BUF_IDX_MAINLEFT][0], &audioBuffer[TAP_INPUT][DSP_BUF_IDX_MAINLEFT][0], MAX_MAIN * SAMPLES_IN_BUFFER * sizeof(float));

	eqProcessBatch(&audioBuffer[TAP_POST_EQ][DSP_BUF_IDX_MAINLEFT], NULL,
		&dsp.peqCoeffs_6BD_EQ[MAX_MIXBUS][0],
		&dsp.peqStates_6BD_EQ[MAX_MIXBUS][0], MAX_MAIN, EQ_6BD_BANDS);
	STOP_CYCLE_COUNT(cyclemap[10], cycletemp);

	// TODO: process dynamics on main L/R/S

	// main-volume
#if DEBUG_COUNT_CYCLES_DETAIL
	START_CYCLE_COUNT(cycletemp);
#endif
	faderProcessBatch(&audioBuffer[TAP_POST_EQ][DSP_BUF_IDX_MAINLEFT],
		&audioBuffer[TAP_POST_FADER][DSP_BUF_IDX_MAINLEFT],
		dsp.mainVolume, MAX_MAIN);
	STOP_CYCLE_COUNT(cyclemap[11], cycletemp);
	#else
	// main-volume
#if DEBUG_COUNT_CYCLES_DETAIL
	START_CYCLE_COUNT(cycletemp);
#endif
	faderProcessBatch(&audioBuffer[TAP_INPUT][DSP_BUF_IDX_MAINLEFT],
		&audioBuffer[TAP_POST_FADER][DSP_BUF_IDX_MAINLEFT],
		dsp.mainVolume, MAX_MAIN);
#if DEBUG_COUNT_CYCLES_DETAIL
	STOP_CYCLE_COUNT(cyclemap[11], cycletemp);
#endif
	#endif




	//  __  __    _  _____ ____  _____  __
	// |  \/  |  / \|_   _|  _ \|_ _\ \/ /
	// | |\/| | / _ \ | | | |_) || | \  /
	// | |  | |/ ___ \| | |  _ < | | /  \
	// |_|  |_/_/   \_\_| |_| \_\___/_/\_\
	// calculate matrices
#if DEBUG_COUNT_CYCLES_DETAIL
	START_CYCLE_COUNT(cycletemp);
#endif

	memset(&audioBuffer[TAP_INPUT][DSP_BUF_IDX_MATRIX][0], 0, MAX_MATRIX * SAMPLES_IN_BUFFER * sizeof(float));

	#pragma loop_count(MAX_MATRIX)
	for (int i_matrix = 0; i_matrix < MAX_MATRIX; i_matrix++) {
		float* matrixInput = &audioBuffer[TAP_INPUT][DSP_BUF_IDX_MATRIX + i_matrix][0];
		float gain = dsp.matrixVolume[i_matrix];
		float* matrixPostFader = &audioBuffer[TAP_POST_FADER][DSP_BUF_IDX_MATRIX + i_matrix][0];

		const short* taps = &dsp.sendMatrixTapPoint[i_matrix][0];
		const float* volumes = &dsp.sendMatrixVolume[i_matrix][0];

		// MixBus -> Matrix
		#pragma loop_count(ACTIVE_MIX_BUSSES)
		for (int i_ch = 0; i_ch < ACTIVE_MIX_BUSSES; i_ch++) {
			float sendGain = volumes[i_ch];

			if (sendGain == 0.0f) continue;

			float* src = &audioBuffer[taps[i_ch]][DSP_BUF_IDX_MIXBUS + i_ch][0];

			#pragma loop_count(SAMPLES_IN_BUFFER, SAMPLES_IN_BUFFER, SAMPLES_IN_BUFFER)
			#pragma vector_for
			for (int s = 0; s < SAMPLES_IN_BUFFER; s++) {
				matrixInput[s] += sendGain * src[s];
			}
		}

		// Main LRS -> Matrix
		#pragma loop_count(MAX_MAIN)
		for (int i_ch = 0; i_ch < MAX_MAIN; i_ch++) {
			float sendGain = volumes[MAX_MIXBUS + i_ch];

			if (sendGain == 0.0f) continue;

			float* src = &audioBuffer[taps[MAX_MIXBUS + i_ch]][DSP_BUF_IDX_MIXBUS + i_ch][0];

			#pragma loop_count(SAMPLES_IN_BUFFER, SAMPLES_IN_BUFFER, SAMPLES_IN_BUFFER)
			#pragma vector_for
			for (int s = 0; s < SAMPLES_IN_BUFFER; s++) {
				matrixInput[s] += sendGain * src[s];
			}
		}

		// matrix volume
		#pragma loop_count(SAMPLES_IN_BUFFER, SAMPLES_IN_BUFFER, SAMPLES_IN_BUFFER)
		#pragma vector_for
		for (int s = 0; s < SAMPLES_IN_BUFFER; s++) {
			matrixPostFader[s] = gain * matrixInput[s];
		}
	}

#if DEBUG_COUNT_CYCLES_DETAIL
	STOP_CYCLE_COUNT(cyclemap[12], cycletemp);
#endif




	//  __  __  ___  _   _ ___ _____ ___  ____  ___ _   _  ____
	// |  \/  |/ _ \| \ | |_ _|_   _/ _ \|  _ \|_ _| \ | |/ ___|
	// | |\/| | | | |  \| || |  | || | | | |_) || ||  \| | |  _
	// | |  | | |_| | |\  || |  | || |_| |  _ < | || |\  | |_| |
	// |_|  |_|\___/|_| \_|___| |_| \___/|_| \_\___|_| \_|\____|
#if DEBUG_COUNT_CYCLES_DETAIL
	START_CYCLE_COUNT(cycletemp);
#endif
	#if DEBUG_DISABLE_MONITOR == 0
	if (dsp.soloActive) {
		float* monLeft = &audioBuffer[TAP_POST_FADER][DSP_BUF_IDX_MONLEFT][0];
		float* monRight = &audioBuffer[TAP_POST_FADER][DSP_BUF_IDX_MONRIGHT][0];

		// clear monitor-buffer
		memset(monLeft, 0, SAMPLES_IN_BUFFER * sizeof(float));

		// accumulate the soloed channels pre-fader into MonitorL/R
		#pragma loop_count(64) // (MAX_CHAN_FPGA + MAX_DSP2_FXRETURN + ACTIVE_MIX_BUSSES)
		for (int i_ch = 0; i_ch < (MAX_CHAN_FPGA + MAX_DSP2_FXRETURN + ACTIVE_MIX_BUSSES); i_ch++) {
			if (dsp.dspChannelSolo[i_ch]) {
			    float* src = &audioBuffer[dsp.monitorChannelTapPoint][DSP_BUF_IDX_DSPCHANNEL + i_ch][0];

				#pragma loop_count(SAMPLES_IN_BUFFER)
				#pragma vector_for
				for (int s = 0; s < SAMPLES_IN_BUFFER; s++) {
					monLeft[s] += src[s];
				}
			}
		}

		if (dsp.mainLrSolo) {
			#pragma loop_count(SAMPLES_IN_BUFFER)
			#pragma vector_for
			for (int s = 0; s < SAMPLES_IN_BUFFER; s++) {
				monLeft[s] += audioBuffer[dsp.monitorMainTapPoint][DSP_BUF_IDX_MAINLEFT][s];
				monLeft[s] += audioBuffer[dsp.monitorMainTapPoint][DSP_BUF_IDX_MAINRIGHT][s];
			}
		}

		if (dsp.mainSubSolo) {
			#pragma loop_count(SAMPLES_IN_BUFFER)
			#pragma vector_for
			for (int s = 0; s < SAMPLES_IN_BUFFER; s++) {
				monLeft[s] += audioBuffer[dsp.monitorMainTapPoint][DSP_BUF_IDX_MAINSUB][s];
			}
		}

		#pragma loop_count(SAMPLES_IN_BUFFER)
		#pragma vector_for
		for (int s = 0; s < SAMPLES_IN_BUFFER; s++) {
			monLeft[s] = monLeft[s] * dsp.monitorVolume;
		}
		// copy left channel to right channel
		memcpy(&monRight[0], &monLeft[0], SAMPLES_IN_BUFFER * sizeof(float));
	}
	else
	{
		// no soloed channels. Put MainL/R to MonitorL/R
		#pragma loop_count(SAMPLES_IN_BUFFER)
		#pragma vector_for
		for (int s = 0; s < SAMPLES_IN_BUFFER; s++) {
			audioBuffer[TAP_POST_FADER][DSP_BUF_IDX_MONLEFT][s] = dsp.monitorVolume * audioBuffer[dsp.monitorMainTapPoint][DSP_BUF_IDX_MAINLEFT][s];
			audioBuffer[TAP_POST_FADER][DSP_BUF_IDX_MONRIGHT][s] = dsp.monitorVolume * audioBuffer[dsp.monitorMainTapPoint][DSP_BUF_IDX_MAINRIGHT][s];
		}
	}
	#endif
#if DEBUG_COUNT_CYCLES_DETAIL
	STOP_CYCLE_COUNT(cyclemap[13], cycletemp);
#endif




	// ========================================================

	//  ____             _   _                  __   ___        _               _     ____       _
	// |  _ \ ___  _   _| |_(_)_ __   __ _     / /  / _ \ _   _| |_ _ __  _   _| |_  |  _ \  ___| | __ _ _   _
	// | |_) / _ \| | | | __| | '_ \ / _` |   / /  | | | | | | | __| '_ \| | | | __| | | | |/ _ \ |/ _` | | | |
	// |  _ < (_) | |_| | |_| | | | | (_| |  / /   | |_| | |_| | |_| |_) | |_| | |_  | |_| |  __/ | (_| | |_| |
	// |_| \_\___/ \__,_|\__|_|_| |_|\__, | /_/     \___/ \__,_|\__| .__/ \__,_|\__| |____/ \___|_|\__,_|\__, |
	//                               |___/                         |_|                                   |___/
#if DEBUG_COUNT_CYCLES_DETAIL
	START_CYCLE_COUNT(cycletemp);
#endif

	// write to SDRAM
	wrapPoint = SAMPLES_IN_DELAYLINE - delayLineHeadOutput;

	#pragma loop_count(MAX_CHAN_FPGA)
	for (int i_ch = 0; i_ch < MAX_CHAN_FPGA; i_ch++)
	{
		float* restrict src = dsp.outputSourcePtr[i_ch];
		float* restrict dst = &delayLineOutput[i_ch][delayLineHeadOutput];

		if (wrapPoint >= SAMPLES_IN_BUFFER) {
			sdramCopy(dst, src, SAMPLES_IN_BUFFER);
		} else {
			sdramCopy(dst, src, wrapPoint);
			sdramCopy(&delayLineOutput[i_ch][0], src + wrapPoint, SAMPLES_IN_BUFFER - wrapPoint);
		}
	}
	// update head only once
	delayLineHeadOutput = (delayLineHeadOutput + SAMPLES_IN_BUFFER >= SAMPLES_IN_DELAYLINE) ? 0 : (delayLineHeadOutput + SAMPLES_IN_BUFFER);

	// read from SDRAM
	#pragma loop_count(MAX_CHAN_FPGA)
	for (int i_ch = 0; i_ch < MAX_CHAN_FPGA; i_ch++) {
		int tail = delayLineHeadOutput - SAMPLES_IN_BUFFER - delayLineTailOffsetOutput[i_ch];
		if (tail < 0) tail += SAMPLES_IN_DELAYLINE;

		float* restrict dst = &delayReadBuffer[i_ch][0];
		float* restrict src_base = &delayLineOutput[i_ch][tail];
		int readWrap = SAMPLES_IN_DELAYLINE - tail;

		if (readWrap >= SAMPLES_IN_BUFFER) {
			sdramCopy(dst, src_base, SAMPLES_IN_BUFFER);
		} else {
			sdramCopy(dst, src_base, readWrap);
			sdramCopy(dst + readWrap, &delayLineOutput[i_ch][0], SAMPLES_IN_BUFFER - readWrap);
		}
	}

	// copy channel buffers to interleaved output-buffer
	sampleOffset = 0;
	#pragma loop_count(SAMPLES_IN_BUFFER)
	#pragma vector_for
	for (int s = 0; s < SAMPLES_IN_BUFFER; s++) {
		bufferSampleIndex = audioBufferOffset + sampleOffset;

		// copy data as interleaved audio for FPGA (with output-delay)
		tdmOffset = 0;
		tdmBufferOffset = 0;
		for (int i_tdm = 0; i_tdm < TDM_INPUTS_FPGA; i_tdm++) {
			bufferTdmIndex = bufferSampleIndex + tdmBufferOffset;

			#pragma loop_count(CHANNELS_PER_TDM)
			for (int i_ch = 0; i_ch < CHANNELS_PER_TDM; i_ch++) {
				dspCh = tdmOffset + i_ch;
				bufferIndex = (bufferTdmIndex + i_ch);

				// output to FPGA as int32_t
				audioTxBuf[bufferIndex] = delayReadBuffer[dspCh][s];
			}

			tdmOffset += CHANNELS_PER_TDM;
			tdmBufferOffset += (BUFFER_COUNT * BUFFER_SIZE);
		}

		// copy data for DSP2 (without delay)
		// keep values of tdmOffset and tdmBufferOffset from previous loop
		#pragma loop_count(3)
		for (int i_tdm = TDM_INPUTS_FPGA; i_tdm < TDM_INPUTS; i_tdm++) {
			bufferTdmIndex = bufferSampleIndex + tdmBufferOffset;

			// output to DSP2 (FX) as float
			for (int i_ch = 0; i_ch < CHANNELS_PER_TDM; i_ch++) {
				dspCh = tdmOffset + i_ch;
				bufferIndex = (bufferTdmIndex + i_ch);

				// output to DSP2 as float
				*(float*)&audioTxBuf[bufferIndex] = dsp.outputSourcePtr[dspCh][s];
			}

			tdmOffset += CHANNELS_PER_TDM;
			tdmBufferOffset += (BUFFER_COUNT * BUFFER_SIZE);
		}

		sampleOffset += CHANNELS_PER_TDM;
	}
#if DEBUG_COUNT_CYCLES_DETAIL
	STOP_CYCLE_COUNT(cyclemap[14], cycletemp);
#endif


	// copy samples for VU-data
#if DEBUG_COUNT_CYCLES_DETAIL
	START_CYCLE_COUNT(cycletemp);
#endif
	audioIoPublishMeters();
#if DEBUG_COUNT_CYCLES_DETAIL
	STOP_CYCLE_COUNT(cyclemap[15], cycletemp);
#endif

	audioProcess = false;
}
