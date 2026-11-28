/*
 * File: My_FOC.c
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

#include "My_FOC.h"
#include "My_FOC_private.h"

/* Exported block signals */
real32_T ACurrent_Sample;              /* '<Root>/ACurrent_Sample' */
real32_T BCurrent_Sample;              /* '<Root>/BCurrent_Sample' */
real32_T CCurrent_Sample;              /* '<Root>/CCurrent_Sample' */
real32_T ElecAngle_rad;                /* '<Root>/ElecAngle_rad' */
int16_T MotorSpdRef;                   /* '<Root>/MotorSpdRef' */
real32_T VBus_Sample;                  /* '<Root>/VBus_Sample' */
real32_T MotorActSpd_rpm;              /* '<Root>/MotorActSpd_rpm' */
boolean_T RunEnable;                   /* '<Root>/RunEnable' */
real32_T IqRef_A;                      /* '<S6>/Iq Command when Run' */
real32_T UAlpha_V;                     /* '<S12>/Minus' */
real32_T UBeta_V;                      /* '<S12>/Add' */
real32_T UVoltage_PWM;                 /* '<S6>/Duty Monitor' */
real32_T VVoltage_PWM;                 /* '<S6>/Duty Monitor' */
real32_T WVoltage_PWM;                 /* '<S6>/Duty Monitor' */
boolean_T SD_MosCtr;                   /* '<S4>/RunAllowed' */

/* Exported block parameters */
real32_T MC_DCurrLopKi_CFG = 7515.0F;  /* Variable: MC_DCurrLopKi_CFG
                                        * Referenced by: '<S8>/D Current Ki'
                                        */
real32_T MC_DCurrLopKp_CFG = 1.03F;    /* Variable: MC_DCurrLopKp_CFG
                                        * Referenced by: '<S8>/D Current Kp'
                                        */
real32_T MC_QCurrLopKi_CFG = 7515.0F;  /* Variable: MC_QCurrLopKi_CFG
                                        * Referenced by: '<S8>/Q Current Ki'
                                        */
real32_T MC_QCurrLopKp_CFG = 1.03F;    /* Variable: MC_QCurrLopKp_CFG
                                        * Referenced by: '<S8>/Q Current Kp'
                                        */
real32_T MC_SpdLopKi_CFG = 0.002F;     /* Variable: MC_SpdLopKi_CFG
                                        * Referenced by: '<S20>/Speed Ki'
                                        */
real32_T MC_SpdLopKp_CFG = 0.001F;     /* Variable: MC_SpdLopKp_CFG
                                        * Referenced by: '<S20>/Speed Kp'
                                        */

/* Block signals (default storage) */
B_My_FOC_T My_FOC_B;

/* Block states (default storage) */
DW_My_FOC_T My_FOC_DW;

/* Real-time model */
static RT_MODEL_My_FOC_T My_FOC_M_;
RT_MODEL_My_FOC_T *const My_FOC_M = &My_FOC_M_;

/* Model step function */
void My_FOC_step(void)
{
  real32_T request;
  real32_T rtb_Product1_c;
  real32_T rtb_SpeedError;
  real32_T scale;
  real32_T theta;
  real32_T vbus;
  uint8_T rtb_DataTypeConversion;

  /* MATLAB Function: '<S1>/Board Run Guard' incorporates:
   *  Inport: '<Root>/ACurrent_Sample'
   *  Inport: '<Root>/BCurrent_Sample'
   *  Inport: '<Root>/CCurrent_Sample'
   *  Inport: '<Root>/ElecAngle_rad'
   *  Inport: '<Root>/MotorActSpd_rpm'
   *  Inport: '<Root>/RunEnable'
   *  Inport: '<Root>/VBus_Sample'
   */
  My_FOC_DW.inhibited = (RunEnable && ((!(fabsf(ACurrent_Sample) <= 0.8F)) || ((
    !(fabsf(BCurrent_Sample) <= 0.8F)) || ((!(fabsf(CCurrent_Sample) <= 0.8F)) ||
    ((!(fabsf(MotorActSpd_rpm) <= 600.0F)) || ((!(ElecAngle_rad >= 0.0F)) ||
    (!(ElecAngle_rad < 6.28318548F)) || (!(VBus_Sample >= 8.0F)) ||
    (!(VBus_Sample <= 16.0F)))))) || My_FOC_DW.inhibited));
  SD_MosCtr = (RunEnable && (!My_FOC_DW.inhibited));
  theta = 0.0F;
  vbus = 12.0F;
  if (SD_MosCtr) {
    theta = ElecAngle_rad;
    vbus = VBus_Sample;
  }

  if (My_FOC_DW.counter % 20U == 19U) {
    int16_T tmp;

    /* Outputs for Function Call SubSystem: '<S1>/MC_LowFrqTask' */
    /* Saturate: '<S20>/Saturation' incorporates:
     *  Inport: '<Root>/MotorSpdRef'
     */
    if (MotorSpdRef > 300) {
      tmp = 300;
    } else if (MotorSpdRef < -300) {
      tmp = -300;
    } else {
      tmp = MotorSpdRef;
    }

    /* End of Saturate: '<S20>/Saturation' */

    /* Sum: '<S20>/Speed Error' incorporates:
     *  DataTypeConversion: '<S20>/Speed Ref to single'
     *  Inport: '<Root>/MotorActSpd_rpm'
     */
    rtb_SpeedError = (real32_T)tmp - MotorActSpd_rpm;

    /* MATLAB Function: '<S20>/Speed PI' incorporates:
     *  Constant: '<S20>/Speed Ki'
     *  Constant: '<S20>/Speed Kp'
     *  MATLAB Function: '<S1>/Board Run Guard'
     */
    My_FOC_B.iqRef = 0.0F;
    if (!SD_MosCtr) {
      My_FOC_DW.integral = 0.0F;
    } else {
      request = MC_SpdLopKp_CFG * rtb_SpeedError + My_FOC_DW.integral;
      My_FOC_B.iqRef = fminf(fmaxf(request, -0.5F), 0.5F);
      if (((request < 0.5F) || (rtb_SpeedError < 0.0F)) && ((request > -0.5F) ||
           (rtb_SpeedError > 0.0F))) {
        My_FOC_DW.integral += 0.001F * MC_SpdLopKi_CFG * rtb_SpeedError;
        My_FOC_DW.integral = fminf(fmaxf(My_FOC_DW.integral, -0.5F), 0.5F);
      }
    }

    /* End of MATLAB Function: '<S20>/Speed PI' */
    /* End of Outputs for SubSystem: '<S1>/MC_LowFrqTask' */
  }

  /* Chart: '<Root>/Scheduler' incorporates:
   *  SubSystem: '<S1>/MC_HighFrqTask'
   */
  /* Sum: '<S7>/Minus' incorporates:
   *  Gain: '<S7>/Gain'
   *  Gain: '<S7>/Gain1'
   *  Inport: '<Root>/BCurrent_Sample'
   *  Inport: '<Root>/CCurrent_Sample'
   */
  rtb_Product1_c = 0.57735F * BCurrent_Sample - 0.57735F * CCurrent_Sample;

  /* Trigonometry: '<S10>/SinCos' */
  rtb_SpeedError = sinf(theta);
  theta = cosf(theta);

  /* Switch: '<S6>/Iq Command when Run' */
  if (SD_MosCtr) {
    /* Switch: '<S6>/Iq Command when Run' */
    IqRef_A = My_FOC_B.iqRef;
  } else {
    /* Switch: '<S6>/Iq Command when Run' incorporates:
     *  Constant: '<S6>/Zero'
     */
    IqRef_A = 0.0F;
  }

  /* End of Switch: '<S6>/Iq Command when Run' */

  /* MATLAB Function: '<S8>/DQ PI with Vector Limit' incorporates:
   *  Constant: '<S6>/Zero'
   *  Constant: '<S8>/D Current Ki'
   *  Constant: '<S8>/D Current Kp'
   *  Constant: '<S8>/Q Current Ki'
   *  Constant: '<S8>/Q Current Kp'
   *  Inport: '<Root>/ACurrent_Sample'
   *  Product: '<S11>/Product'
   *  Product: '<S11>/Product1'
   *  Product: '<S11>/Product2'
   *  Product: '<S11>/Product3'
   *  Sum: '<S11>/Add'
   *  Sum: '<S11>/Add1'
   */
  request = 0.0F;
  scale = 0.0F;
  if (!SD_MosCtr) {
    My_FOC_DW.sumD = 0.0F;
    My_FOC_DW.sumQ = 0.0F;
  } else {
    real32_T errorD;
    real32_T magnitude;
    real32_T requestedD;
    real32_T requestedQ;
    real32_T voltageLimit;
    errorD = 0.0F - (ACurrent_Sample * theta + rtb_Product1_c * rtb_SpeedError);
    rtb_Product1_c = IqRef_A - (theta * rtb_Product1_c - rtb_SpeedError *
      ACurrent_Sample);
    requestedD = MC_DCurrLopKp_CFG * errorD + My_FOC_DW.sumD;
    requestedQ = MC_QCurrLopKp_CFG * rtb_Product1_c + My_FOC_DW.sumQ;
    voltageLimit = 0.519615233F * vbus;
    magnitude = sqrtf(requestedD * requestedD + requestedQ * requestedQ);
    request = requestedD;
    scale = requestedQ;
    if (magnitude > voltageLimit) {
      scale = voltageLimit / magnitude;
      request = requestedD * scale;
      scale *= requestedQ;
    }

    My_FOC_DW.sumD += ((request - requestedD) * 1000.0F + MC_DCurrLopKi_CFG *
                       errorD) * 5.0E-5F;
    My_FOC_DW.sumQ += ((scale - requestedQ) * 1000.0F + MC_QCurrLopKi_CFG *
                       rtb_Product1_c) * 5.0E-5F;
    My_FOC_DW.sumD = fminf(fmaxf(My_FOC_DW.sumD, -voltageLimit), voltageLimit);
    My_FOC_DW.sumQ = fminf(fmaxf(My_FOC_DW.sumQ, -voltageLimit), voltageLimit);
  }

  /* Sum: '<S12>/Minus' incorporates:
   *  MATLAB Function: '<S8>/DQ PI with Vector Limit'
   *  Product: '<S12>/Product'
   *  Product: '<S12>/Product1'
   */
  UAlpha_V = request * theta - scale * rtb_SpeedError;

  /* Sum: '<S12>/Add' incorporates:
   *  MATLAB Function: '<S8>/DQ PI with Vector Limit'
   *  Product: '<S12>/Product2'
   *  Product: '<S12>/Product3'
   */
  UBeta_V = theta * scale + request * rtb_SpeedError;

  /* DataTypeConversion: '<S16>/Data Type Conversion' incorporates:
   *  Fcn: '<S16>/A'
   *  Fcn: '<S16>/B'
   *  Fcn: '<S16>/C'
   *  Gain: '<S16>/Gain'
   *  Gain: '<S16>/Gain1'
   *  Sum: '<S16>/Add'
   *  Switch: '<S16>/Switch'
   *  Switch: '<S16>/Switch1'
   *  Switch: '<S16>/Switch2'
   */
  rtb_DataTypeConversion = (uint8_T)((((((UAlpha_V * 0.866025388F - 0.5F *
    UBeta_V > 0.0F) << 7) + ((uint32_T)(UBeta_V > 0.0F) << 6)) + ((uint32_T)
    ((-UAlpha_V * 0.866025388F - 0.5F * UBeta_V > 0.0F) << 7) << 1)) >> 1) >> 5);

  /* Gain: '<S19>/Gain2' */
  theta = 0.866025388F * UBeta_V;

  /* Gain: '<S19>/Gain' */
  rtb_SpeedError = 1.5F * UAlpha_V;

  /* Product: '<S19>/Product1' incorporates:
   *  Math: '<S19>/Math Reciprocal'
   *
   * About '<S19>/Math Reciprocal':
   *  Operator: reciprocal
   */
  rtb_Product1_c = 1.0F / vbus;

  /* MultiPortSwitch: '<S17>/Multiport Switch' incorporates:
   *  Gain: '<S17>/Gain'
   *  Gain: '<S17>/Gain1'
   *  Gain: '<S17>/Gain2'
   *  Gain: '<S19>/Gain1'
   *  Product: '<S19>/Product'
   *  Product: '<S19>/Product2'
   *  Product: '<S19>/Product3'
   *  Sum: '<S19>/Add'
   *  Sum: '<S19>/Subtract'
   */
  switch (rtb_DataTypeConversion) {
   case 1:
    vbus = (theta - rtb_SpeedError) * rtb_Product1_c;

    /* MultiPortSwitch: '<S17>/Multiport Switch1' incorporates:
     *  Product: '<S19>/Product2'
     *  Product: '<S19>/Product3'
     *  Sum: '<S19>/Add'
     *  Sum: '<S19>/Subtract'
     */
    request = (theta + rtb_SpeedError) * rtb_Product1_c;
    break;

   case 2:
    vbus = (theta + rtb_SpeedError) * rtb_Product1_c;

    /* MultiPortSwitch: '<S17>/Multiport Switch1' incorporates:
     *  Gain: '<S17>/Gain'
     *  Gain: '<S19>/Gain1'
     *  Product: '<S19>/Product'
     *  Product: '<S19>/Product2'
     *  Sum: '<S19>/Add'
     */
    request = -(1.73205078F * UBeta_V * rtb_Product1_c);
    break;

   case 3:
    vbus = -((theta - rtb_SpeedError) * rtb_Product1_c);

    /* MultiPortSwitch: '<S17>/Multiport Switch1' incorporates:
     *  Gain: '<S17>/Gain2'
     *  Gain: '<S19>/Gain1'
     *  Product: '<S19>/Product'
     *  Product: '<S19>/Product3'
     *  Sum: '<S19>/Subtract'
     */
    request = 1.73205078F * UBeta_V * rtb_Product1_c;
    break;

   case 4:
    vbus = -(1.73205078F * UBeta_V * rtb_Product1_c);

    /* MultiPortSwitch: '<S17>/Multiport Switch1' incorporates:
     *  Gain: '<S17>/Gain'
     *  Gain: '<S19>/Gain1'
     *  Product: '<S19>/Product'
     *  Product: '<S19>/Product3'
     *  Sum: '<S19>/Subtract'
     */
    request = (theta - rtb_SpeedError) * rtb_Product1_c;
    break;

   case 5:
    vbus = 1.73205078F * UBeta_V * rtb_Product1_c;

    /* MultiPortSwitch: '<S17>/Multiport Switch1' incorporates:
     *  Gain: '<S17>/Gain1'
     *  Gain: '<S19>/Gain1'
     *  Product: '<S19>/Product'
     *  Product: '<S19>/Product2'
     *  Sum: '<S19>/Add'
     */
    request = -((theta + rtb_SpeedError) * rtb_Product1_c);
    break;

   default:
    vbus = -((theta + rtb_SpeedError) * rtb_Product1_c);

    /* MultiPortSwitch: '<S17>/Multiport Switch1' incorporates:
     *  Gain: '<S17>/Gain1'
     *  Gain: '<S17>/Gain2'
     *  Product: '<S19>/Product2'
     *  Product: '<S19>/Product3'
     *  Sum: '<S19>/Add'
     *  Sum: '<S19>/Subtract'
     */
    request = -((theta - rtb_SpeedError) * rtb_Product1_c);
    break;
  }

  /* End of MultiPortSwitch: '<S17>/Multiport Switch' */

  /* Switch: '<S17>/Switch' incorporates:
   *  Constant: '<S15>/Tpwm'
   *  Fcn: '<S17>/A'
   *  Fcn: '<S17>/A1'
   *  Fcn: '<S17>/A2'
   *  Switch: '<S17>/Switch1'
   */
  if ((1.0F - request) - vbus > 0.0F) {
    rtb_SpeedError = vbus;
    theta = request;
  } else {
    /* Fcn: '<S17>/A' incorporates:
     *  Fcn: '<S17>/A2'
     */
    theta = vbus + request;
    rtb_SpeedError = vbus / theta;
    theta = request / theta;
  }

  /* End of Switch: '<S17>/Switch' */

  /* Abs: '<S17>/Abs' */
  rtb_SpeedError = fabsf(rtb_SpeedError);

  /* Abs: '<S17>/Abs1' */
  theta = fabsf(theta);

  /* MultiPortSwitch: '<S18>/Multiport Switch' incorporates:
   *  Constant: '<S15>/Tpwm'
   *  Fcn: '<S18>/A'
   *  Fcn: '<S18>/A1'
   *  Fcn: '<S18>/A2'
   */
  switch (rtb_DataTypeConversion) {
   case 1:
    vbus = ((1.0F - rtb_SpeedError) + theta) / 2.0F;

    /* MultiPortSwitch: '<S18>/Multiport Switch1' incorporates:
     *  Constant: '<S15>/Tpwm'
     *  Fcn: '<S18>/A'
     *  Fcn: '<S18>/A1'
     */
    request = ((rtb_SpeedError + 1.0F) + theta) / 2.0F;

    /* MultiPortSwitch: '<S18>/Multiport Switch2' incorporates:
     *  Constant: '<S15>/Tpwm'
     *  Fcn: '<S18>/A2'
     */
    rtb_SpeedError = ((1.0F - theta) - rtb_SpeedError) / 2.0F;
    break;

   case 2:
    vbus = ((rtb_SpeedError + 1.0F) + theta) / 2.0F;

    /* MultiPortSwitch: '<S18>/Multiport Switch1' incorporates:
     *  Constant: '<S15>/Tpwm'
     *  Fcn: '<S18>/A'
     *  Fcn: '<S18>/A2'
     */
    request = ((1.0F - theta) - rtb_SpeedError) / 2.0F;

    /* MultiPortSwitch: '<S18>/Multiport Switch2' incorporates:
     *  Constant: '<S15>/Tpwm'
     *  Fcn: '<S18>/A1'
     */
    rtb_SpeedError = ((1.0F - rtb_SpeedError) + theta) / 2.0F;
    break;

   case 3:
    vbus = ((rtb_SpeedError + 1.0F) + theta) / 2.0F;

    /* MultiPortSwitch: '<S18>/Multiport Switch1' incorporates:
     *  Constant: '<S15>/Tpwm'
     *  Fcn: '<S18>/A'
     *  Fcn: '<S18>/A1'
     */
    request = ((1.0F - rtb_SpeedError) + theta) / 2.0F;

    /* MultiPortSwitch: '<S18>/Multiport Switch2' incorporates:
     *  Constant: '<S15>/Tpwm'
     *  Fcn: '<S18>/A2'
     */
    rtb_SpeedError = ((1.0F - theta) - rtb_SpeedError) / 2.0F;
    break;

   case 4:
    vbus = ((1.0F - theta) - rtb_SpeedError) / 2.0F;

    /* MultiPortSwitch: '<S18>/Multiport Switch1' incorporates:
     *  Constant: '<S15>/Tpwm'
     *  Fcn: '<S18>/A1'
     *  Fcn: '<S18>/A2'
     */
    request = ((1.0F - rtb_SpeedError) + theta) / 2.0F;

    /* MultiPortSwitch: '<S18>/Multiport Switch2' incorporates:
     *  Constant: '<S15>/Tpwm'
     *  Fcn: '<S18>/A'
     */
    rtb_SpeedError = ((rtb_SpeedError + 1.0F) + theta) / 2.0F;
    break;

   case 5:
    vbus = ((1.0F - theta) - rtb_SpeedError) / 2.0F;

    /* MultiPortSwitch: '<S18>/Multiport Switch1' incorporates:
     *  Constant: '<S15>/Tpwm'
     *  Fcn: '<S18>/A'
     *  Fcn: '<S18>/A2'
     */
    request = ((rtb_SpeedError + 1.0F) + theta) / 2.0F;

    /* MultiPortSwitch: '<S18>/Multiport Switch2' incorporates:
     *  Constant: '<S15>/Tpwm'
     *  Fcn: '<S18>/A1'
     */
    rtb_SpeedError = ((1.0F - rtb_SpeedError) + theta) / 2.0F;
    break;

   default:
    vbus = ((1.0F - rtb_SpeedError) + theta) / 2.0F;

    /* MultiPortSwitch: '<S18>/Multiport Switch1' incorporates:
     *  Constant: '<S15>/Tpwm'
     *  Fcn: '<S18>/A1'
     *  Fcn: '<S18>/A2'
     */
    request = ((1.0F - theta) - rtb_SpeedError) / 2.0F;

    /* MultiPortSwitch: '<S18>/Multiport Switch2' incorporates:
     *  Constant: '<S15>/Tpwm'
     *  Fcn: '<S18>/A'
     */
    rtb_SpeedError = ((rtb_SpeedError + 1.0F) + theta) / 2.0F;
    break;
  }

  /* End of MultiPortSwitch: '<S18>/Multiport Switch' */

  /* MATLAB Function: '<S6>/Duty Monitor' */
  UVoltage_PWM = 0.0F;
  VVoltage_PWM = 0.0F;
  WVoltage_PWM = 0.0F;
  if (SD_MosCtr) {
    UVoltage_PWM = fminf(fmaxf(0.0F, vbus), 0.95F);
    VVoltage_PWM = fminf(fmaxf(0.0F, request), 0.95F);
    WVoltage_PWM = fminf(fmaxf(0.0F, rtb_SpeedError), 0.95F);
  }

  /* End of MATLAB Function: '<S6>/Duty Monitor' */
  if (My_FOC_DW.counter >= 1000000000U) {
    My_FOC_DW.counter = 0U;
  } else {
    uint32_T qY;
    qY = My_FOC_DW.counter + /*MW:OvSatOk*/ 1U;
    if (My_FOC_DW.counter + 1U < My_FOC_DW.counter) {
      qY = MAX_uint32_T;
    }

    My_FOC_DW.counter = qY;
  }
}

/* Model initialize function */
void My_FOC_initialize(void)
{
  /* (no initialization code required) */
}

/* Model terminate function */
void My_FOC_terminate(void)
{
  /* (no terminate code required) */
}

/*
 * File trailer for generated code.
 *
 * [EOF]
 */
