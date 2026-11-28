/*
 * File: My_FOC.h
 *
 * Code generated for Simulink model 'My_FOC'.
 *
 * Model version                  : 1.73
 * Simulink Coder version         : 9.6 (R2021b) 14-May-2021
 * C/C++ source code generated on : Sat Nov 28 17:42:20 2026
 *
 * Target selection: ert.tlc
 * Embedded hardware selection: ARM Compatible->ARM Cortex-M
 * Code generation objectives: Unspecified
 * Validation result: Not run
 */

#ifndef RTW_HEADER_My_FOC_h_
#define RTW_HEADER_My_FOC_h_
#include <math.h>
#ifndef My_FOC_COMMON_INCLUDES_
#define My_FOC_COMMON_INCLUDES_
#include "rtwtypes.h"
#endif                                 /* My_FOC_COMMON_INCLUDES_ */

#include "My_FOC_types.h"

/* Macros for accessing real-time model data structure */
#ifndef rtmGetErrorStatus
#define rtmGetErrorStatus(rtm)         ((rtm)->errorStatus)
#endif

#ifndef rtmSetErrorStatus
#define rtmSetErrorStatus(rtm, val)    ((rtm)->errorStatus = (val))
#endif

/* Block signals (default storage) */
typedef struct {
  real32_T iqRef;                      /* '<S20>/Speed PI' */
} B_My_FOC_T;

/* Block states (default storage) for system '<Root>' */
typedef struct {
  real32_T sumD;                       /* '<S8>/DQ PI with Vector Limit' */
  real32_T sumQ;                       /* '<S8>/DQ PI with Vector Limit' */
  real32_T integral;                   /* '<S20>/Speed PI' */
  uint32_T counter;                    /* '<Root>/Scheduler' */
  boolean_T inhibited;                 /* '<S1>/Board Run Guard' */
} DW_My_FOC_T;

/* Real-time Model Data Structure */
struct tag_RTM_My_FOC_T {
  const char_T * volatile errorStatus;
};

/* Block signals (default storage) */
extern B_My_FOC_T My_FOC_B;

/* Block states (default storage) */
extern DW_My_FOC_T My_FOC_DW;

/*
 * Exported Global Signals
 *
 * Note: Exported global signals are block signals with an exported global
 * storage class designation.  Code generation will declare the memory for
 * these signals and export their symbols.
 *
 */
extern real32_T ACurrent_Sample;       /* '<Root>/ACurrent_Sample' */
extern real32_T BCurrent_Sample;       /* '<Root>/BCurrent_Sample' */
extern real32_T CCurrent_Sample;       /* '<Root>/CCurrent_Sample' */
extern real32_T ElecAngle_rad;         /* '<Root>/ElecAngle_rad' */
extern int16_T MotorSpdRef;            /* '<Root>/MotorSpdRef' */
extern real32_T VBus_Sample;           /* '<Root>/VBus_Sample' */
extern real32_T MotorActSpd_rpm;       /* '<Root>/MotorActSpd_rpm' */
extern boolean_T RunEnable;            /* '<Root>/RunEnable' */
extern real32_T IqRef_A;               /* '<S6>/Iq Command when Run' */
extern real32_T UAlpha_V;              /* '<S12>/Minus' */
extern real32_T UBeta_V;               /* '<S12>/Add' */
extern real32_T UVoltage_PWM;          /* '<S6>/Duty Monitor' */
extern real32_T VVoltage_PWM;          /* '<S6>/Duty Monitor' */
extern real32_T WVoltage_PWM;          /* '<S6>/Duty Monitor' */
extern boolean_T SD_MosCtr;            /* '<S4>/RunAllowed' */

/*
 * Exported Global Parameters
 *
 * Note: Exported global parameters are tunable parameters with an exported
 * global storage class designation.  Code generation will declare the memory for
 * these parameters and exports their symbols.
 *
 */
extern real32_T MC_DCurrLopKi_CFG;     /* Variable: MC_DCurrLopKi_CFG
                                        * Referenced by: '<S8>/D Current Ki'
                                        */
extern real32_T MC_DCurrLopKp_CFG;     /* Variable: MC_DCurrLopKp_CFG
                                        * Referenced by: '<S8>/D Current Kp'
                                        */
extern real32_T MC_QCurrLopKi_CFG;     /* Variable: MC_QCurrLopKi_CFG
                                        * Referenced by: '<S8>/Q Current Ki'
                                        */
extern real32_T MC_QCurrLopKp_CFG;     /* Variable: MC_QCurrLopKp_CFG
                                        * Referenced by: '<S8>/Q Current Kp'
                                        */
extern real32_T MC_SpdLopKi_CFG;       /* Variable: MC_SpdLopKi_CFG
                                        * Referenced by: '<S20>/Speed Ki'
                                        */
extern real32_T MC_SpdLopKp_CFG;       /* Variable: MC_SpdLopKp_CFG
                                        * Referenced by: '<S20>/Speed Kp'
                                        */

/* Model entry point functions */
extern void My_FOC_initialize(void);
extern void My_FOC_step(void);
extern void My_FOC_terminate(void);

/* Real-time Model object */
extern RT_MODEL_My_FOC_T *const My_FOC_M;

/*-
 * These blocks were eliminated from the model due to optimizations:
 *
 * Block '<S17>/Scope' : Unused code path elimination
 */

/*-
 * The generated code includes comments that allow you to trace directly
 * back to the appropriate location in the model.  The basic format
 * is <system>/block_name, where system is the system number (uniquely
 * assigned by Simulink) and block_name is the name of the block.
 *
 * Use the MATLAB hilite_system command to trace the generated code back
 * to the model.  For example,
 *
 * hilite_system('<S3>')    - opens system 3
 * hilite_system('<S3>/Kp') - opens and selects block Kp which resides in S3
 *
 * Here is the system hierarchy for this model
 *
 * '<Root>' : 'My_FOC'
 * '<S1>'   : 'My_FOC/PMSM_MC'
 * '<S2>'   : 'My_FOC/Scheduler'
 * '<S3>'   : 'My_FOC/PMSM_MC/Board Run Guard'
 * '<S4>'   : 'My_FOC/PMSM_MC/MC_HighFrqTask'
 * '<S5>'   : 'My_FOC/PMSM_MC/MC_LowFrqTask'
 * '<S6>'   : 'My_FOC/PMSM_MC/MC_HighFrqTask/FOC'
 * '<S7>'   : 'My_FOC/PMSM_MC/MC_HighFrqTask/FOC/Clarke'
 * '<S8>'   : 'My_FOC/PMSM_MC/MC_HighFrqTask/FOC/CurrentLop'
 * '<S9>'   : 'My_FOC/PMSM_MC/MC_HighFrqTask/FOC/Duty Monitor'
 * '<S10>'  : 'My_FOC/PMSM_MC/MC_HighFrqTask/FOC/ElecAgCorrect'
 * '<S11>'  : 'My_FOC/PMSM_MC/MC_HighFrqTask/FOC/Park'
 * '<S12>'  : 'My_FOC/PMSM_MC/MC_HighFrqTask/FOC/Parker inverse transform'
 * '<S13>'  : 'My_FOC/PMSM_MC/MC_HighFrqTask/FOC/SVPWM'
 * '<S14>'  : 'My_FOC/PMSM_MC/MC_HighFrqTask/FOC/CurrentLop/DQ PI with Vector Limit'
 * '<S15>'  : 'My_FOC/PMSM_MC/MC_HighFrqTask/FOC/SVPWM/SevenSegSVPWM'
 * '<S16>'  : 'My_FOC/PMSM_MC/MC_HighFrqTask/FOC/SVPWM/SevenSegSVPWM/SectorCaulate'
 * '<S17>'  : 'My_FOC/PMSM_MC/MC_HighFrqTask/FOC/SVPWM/SevenSegSVPWM/T1T2Caculate'
 * '<S18>'  : 'My_FOC/PMSM_MC/MC_HighFrqTask/FOC/SVPWM/SevenSegSVPWM/TcmCaculate'
 * '<S19>'  : 'My_FOC/PMSM_MC/MC_HighFrqTask/FOC/SVPWM/SevenSegSVPWM/XYZCaculate'
 * '<S20>'  : 'My_FOC/PMSM_MC/MC_LowFrqTask/SpdLoop'
 * '<S21>'  : 'My_FOC/PMSM_MC/MC_LowFrqTask/SpdLoop/Speed PI'
 */
#endif                                 /* RTW_HEADER_My_FOC_h_ */

/*
 * File trailer for generated code.
 *
 * [EOF]
 */
