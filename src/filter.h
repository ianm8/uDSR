#ifndef FILTER_H
#define FILTER_H

#define JNR_FILTER_LENGTH 8
#define BANDWIDTH_2200 1u
#define BANDWIDTH_2400 2u
#define BANDWIDTH_2600 3u
#define BANDWIDTH_2800 4u
#define BANDWIDTH_3000 5u
#define FIR_LENGTH 256
#define MA_FILTER_LENGTH 8
#define ADC_FILTER_LENGTH 16
#define MA_FILTER_MASK (MA_FILTER_LENGTH-1)
#define __mac_pair(_a,_b,_h) acc += (_h)*(w[_a] + w[_b])

namespace FILTER
{
  static const float __not_in_flash_func(ma4i)(const float v1)
  {
    static float delay1[MA_FILTER_LENGTH] = { 0 };
    static float delay2[MA_FILTER_LENGTH] = { 0 };
    static float delay3[MA_FILTER_LENGTH] = { 0 };
    static float delay4[MA_FILTER_LENGTH] = { 0 };
    static float sum1 = 0;
    static float sum2 = 0;
    static float sum3 = 0;
    static float sum4 = 0;
    static uint8_t p = 0;
    sum1 = sum1 - delay1[p] + v1;
    delay1[p] = v1;
    const float v2 = sum1 / (float)MA_FILTER_LENGTH;
    sum2 = sum2 - delay2[p] + v2;
    delay2[p] = v2;
    const float v3 = sum2 / (float)MA_FILTER_LENGTH;
    sum3 = sum3 - delay3[p] + v3;
    delay3[p] = v3;
    const float v4 = sum3 / (float)MA_FILTER_LENGTH;
    sum4 = sum4 - delay4[p] + v4;
    delay4[p] = v4;
    p++;
    p &= MA_FILTER_MASK;
    return sum4 / (float)MA_FILTER_LENGTH;
  }

  static const float __not_in_flash_func(ma4q)(const float v1)
  {
    static float delay1[MA_FILTER_LENGTH] = { 0 };
    static float delay2[MA_FILTER_LENGTH] = { 0 };
    static float delay3[MA_FILTER_LENGTH] = { 0 };
    static float delay4[MA_FILTER_LENGTH] = { 0 };
    static float sum1 = 0;
    static float sum2 = 0;
    static float sum3 = 0;
    static float sum4 = 0;
    static uint8_t p = 0;
    sum1 = sum1 - delay1[p] + v1;
    delay1[p] = v1;
    const float v2 = sum1 / (float)MA_FILTER_LENGTH;
    sum2 = sum2 - delay2[p] + v2;
    delay2[p] = v2;
    const float v3 = sum2 / (float)MA_FILTER_LENGTH;
    sum3 = sum3 - delay3[p] + v3;
    delay3[p] = v3;
    const float v4 = sum3 / (float)MA_FILTER_LENGTH;
    sum4 = sum4 - delay4[p] + v4;
    delay4[p] = v4;
    p++;
    p &= MA_FILTER_MASK;
    return sum4 / (float)MA_FILTER_LENGTH;
  }

  static float __not_in_flash_func(dcf)(const float in)
  {
    // single pole IIR high-pass filter
    //static const float k = 0.004f; // <100Hz
    //static const float k = 0.01f; // ~100Hz
    //static const float k = 0.1f; // ~300Hz
    static const float k = 0.05f; // ~200Hz
    static float s = 0;
    static float x1 = 0;
    static float y1 = 0;
    s -= x1;
    x1 = in;
    s += x1 - y1 * k;
    return (y1 = s);
  }

  static float __not_in_flash_func(dc1f)(const float in)
  {
    static const float k = 0.05f;
    static float s = 0;
    static float x1 = 0;
    static float y1 = 0;
    s -= x1;
    x1 = in;
    s += x1 - y1 * k;
    return (y1 = s);
  }

  static float __not_in_flash_func(dc2f)(const float in)
  {
    static const float k = 0.05f;
    static float s = 0;
    static float x1 = 0;
    static float y1 = 0;
    s -= x1;
    x1 = in;
    s += x1 - y1 * k;
    return (y1 = s);
  }

  // 4-section all-pass pair, 150-3000 Hz @ 31250 Hz
  // phase(fap1f) - phase(fap2f) = -90 degrees, within 0.030 degrees
  // worst-case opposite-sideband suppression 71.7 dB
  static const float __not_in_flash_func(fap1f)(const float s)
  {
    // all pass 41.9 @ 31250
    // all pass 280 @ 31250
    // all pass 908 @ 31250
    // all pass 3224 @ 31250
    static const float k1 = 0.9916065f;
    static const float k2 = 0.9453122f;
    static const float k3 = 0.8322739f;
    static const float k4 = 0.4970640f;
    static float x1 = 0.0f;
    static float y1 = 0.0f;
    static float x2 = 0.0f;
    static float y2 = 0.0f;
    static float x3 = 0.0f;
    static float y3 = 0.0f;
    static float x4 = 0.0f;
    static float y4 = 0.0f;
    y1 = (k1 * (s + y1)) - x1;
    x1 = s;
    y2 = (k2 * (y1 + y2)) - x2;
    x2 = y1;
    y3 = (k3 * (y2 + y3)) - x3;
    x3 = y2;
    y4 = (k4 * (y3 + y4)) - x4;
    x4 = y3;
    return y4;
  }

  static const float __not_in_flash_func(fap2f)(const float s)
  {
    // all pass 139 @ 31250
    // all pass 509 @ 31250
    // all pass 1645 @ 31250
    // all pass 8345 @ 31250
    static const float k1 = 0.9724555f;
    static const float k2 = 0.9024980f;
    static const float k3 = 0.7139754f;
    static const float k4 = -0.0535530f;
    static float x1 = 0.0f;
    static float y1 = 0.0f;
    static float x2 = 0.0f;
    static float y2 = 0.0f;
    static float x3 = 0.0f;
    static float y3 = 0.0f;
    static float x4 = 0.0f;
    static float y4 = 0.0f;
    y1 = (k1 * (s + y1)) - x1;
    x1 = s;
    y2 = (k2 * (y1 + y2)) - x2;
    x2 = y1;
    y3 = (k3 * (y2 + y3)) - x3;
    x3 = y2;
    y4 = (k4 * (y3 + y4)) - x4;
    x4 = y3;
    return y4;
  }

  static const float __not_in_flash_func(lpf_2200f_rx)(const float sample)
  {
    // 31250
    // 2200 Hz
    // att: 60dB
    // 255 taps
    // symmetric: 255 taps as 127 pairs + centre tap. Each sample is
    // written twice, 255 apart, so the newest 255 samples are always
    // contiguous at x[p]..x[p+254]: no index wrap, fixed offsets.
    static float x[2*255] = { 0.0f };
    static uint32_t p = 0;
    if (p == 0)
    {
      p = 255;
    }
    p--;
    x[p] = sample;
    x[p+255] = sample;
    const float *w = &x[p];
    float acc = 0;
    __mac_pair(0, 254, -0.000019f);
    __mac_pair(1, 253, -0.000042f);
    __mac_pair(2, 252, -0.000062f);
    __mac_pair(3, 251, -0.000073f);
    __mac_pair(4, 250, -0.000069f);
    __mac_pair(5, 249, -0.000048f);
    __mac_pair(6, 248, -0.000012f);
    __mac_pair(7, 247, 0.000036f);
    __mac_pair(8, 246, 0.000085f);
    __mac_pair(9, 245, 0.000125f);
    __mac_pair(10, 244, 0.000145f);
    __mac_pair(11, 243, 0.000137f);
    __mac_pair(12, 242, 0.000098f);
    __mac_pair(13, 241, 0.00003f);
    __mac_pair(14, 240, -0.000056f);
    __mac_pair(15, 239, -0.000143f);
    __mac_pair(16, 238, -0.000214f);
    __mac_pair(17, 237, -0.00025f);
    __mac_pair(18, 236, -0.000238f);
    __mac_pair(19, 235, -0.000174f);
    __mac_pair(20, 234, -0.000063f);
    __mac_pair(21, 233, 0.000077f);
    __mac_pair(22, 232, 0.000219f);
    __mac_pair(23, 231, 0.000335f);
    __mac_pair(24, 230, 0.000396f);
    __mac_pair(25, 229, 0.000381f);
    __mac_pair(26, 228, 0.000285f);
    __mac_pair(27, 227, 0.000118f);
    __mac_pair(28, 226, -0.000095f);
    __mac_pair(29, 225, -0.000313f);
    __mac_pair(30, 224, -0.000493f);
    __mac_pair(31, 223, -0.00059f);
    __mac_pair(32, 222, -0.000577f);
    __mac_pair(33, 221, -0.000443f);
    __mac_pair(34, 220, -0.000203f);
    __mac_pair(35, 219, 0.000106f);
    __mac_pair(36, 218, 0.000426f);
    __mac_pair(37, 217, 0.000692f);
    __mac_pair(38, 216, 0.000844f);
    __mac_pair(39, 215, 0.000838f);
    __mac_pair(40, 214, 0.00066f);
    __mac_pair(41, 213, 0.000328f);
    __mac_pair(42, 212, -0.000103f);
    __mac_pair(43, 211, -0.000556f);
    __mac_pair(44, 210, -0.000938f);
    __mac_pair(45, 209, -0.001166f);
    __mac_pair(46, 208, -0.001178f);
    __mac_pair(47, 207, -0.00095f);
    __mac_pair(48, 206, -0.000508f);
    __mac_pair(49, 205, 0.000078f);
    __mac_pair(50, 204, 0.000701f);
    __mac_pair(51, 203, 0.001237f);
    __mac_pair(52, 202, 0.00157f);
    __mac_pair(53, 201, 0.001613f);
    __mac_pair(54, 200, 0.001333f);
    __mac_pair(55, 199, 0.000758f);
    __mac_pair(56, 198, -0.000019f);
    __mac_pair(57, 197, -0.000858f);
    __mac_pair(58, 196, -0.001594f);
    __mac_pair(59, 195, -0.002069f);
    __mac_pair(60, 194, -0.002165f);
    __mac_pair(61, 193, -0.001831f);
    __mac_pair(62, 192, -0.0011f);
    __mac_pair(63, 191, -0.000088f);
    __mac_pair(64, 190, 0.001024f);
    __mac_pair(65, 189, 0.002018f);
    __mac_pair(66, 188, 0.002685f);
    __mac_pair(67, 187, 0.002862f);
    __mac_pair(68, 186, 0.002477f);
    __mac_pair(69, 185, 0.001562f);
    __mac_pair(70, 184, 0.000261f);
    __mac_pair(71, 183, -0.001194f);
    __mac_pair(72, 182, -0.002522f);
    __mac_pair(73, 181, -0.003445f);
    __mac_pair(74, 180, -0.003746f);
    __mac_pair(75, 179, -0.003316f);
    __mac_pair(76, 178, -0.002186f);
    __mac_pair(77, 177, -0.000528f);
    __mac_pair(78, 176, 0.001363f);
    __mac_pair(79, 175, 0.003126f);
    __mac_pair(80, 174, 0.004396f);
    __mac_pair(81, 173, 0.00488f);
    __mac_pair(82, 172, 0.00442f);
    __mac_pair(83, 171, 0.003035f);
    __mac_pair(84, 170, 0.000931f);
    __mac_pair(85, 169, -0.001524f);
    __mac_pair(86, 168, -0.003866f);
    __mac_pair(87, 167, -0.005615f);
    __mac_pair(88, 166, -0.006373f);
    __mac_pair(89, 165, -0.005909f);
    __mac_pair(90, 164, -0.004217f);
    __mac_pair(91, 163, -0.001537f);
    __mac_pair(92, 162, 0.001673f);
    __mac_pair(93, 161, 0.004815f);
    __mac_pair(94, 160, 0.007251f);
    __mac_pair(95, 159, 0.008432f);
    __mac_pair(96, 158, 0.008014f);
    __mac_pair(97, 157, 0.00594f);
    __mac_pair(98, 156, 0.002478f);
    __mac_pair(99, 155, -0.001804f);
    __mac_pair(100, 154, -0.006122f);
    __mac_pair(101, 153, -0.009613f);
    __mac_pair(102, 152, -0.011496f);
    __mac_pair(103, 151, -0.011234f);
    __mac_pair(104, 150, -0.008658f);
    __mac_pair(105, 149, -0.004042f);
    __mac_pair(106, 148, 0.001911f);
    __mac_pair(107, 147, 0.008158f);
    __mac_pair(108, 146, 0.013479f);
    __mac_pair(109, 145, 0.016695f);
    __mac_pair(110, 144, 0.016891f);
    __mac_pair(111, 143, 0.013623f);
    __mac_pair(112, 142, 0.007056f);
    __mac_pair(113, 141, -0.001991f);
    __mac_pair(114, 140, -0.012107f);
    __mac_pair(115, 139, -0.02146f);
    __mac_pair(116, 138, -0.028052f);
    __mac_pair(117, 137, -0.030029f);
    __mac_pair(118, 136, -0.025986f);
    __mac_pair(119, 135, -0.015232f);
    __mac_pair(120, 134, 0.00204f);
    __mac_pair(121, 133, 0.024712f);
    __mac_pair(122, 132, 0.050827f);
    __mac_pair(123, 131, 0.077816f);
    __mac_pair(124, 130, 0.102819f);
    __mac_pair(125, 129, 0.123061f);
    __mac_pair(126, 128, 0.136232f);
    acc += (0.1408f)*w[127];
    return acc;
  }

  static const float __not_in_flash_func(lpf_2400f_rx)(const float sample)
  {
    // 31250
    // 2400 Hz
    // att: 60dB
    // 255 taps
    // symmetric: 255 taps as 127 pairs + centre tap. Each sample is
    // written twice, 255 apart, so the newest 255 samples are always
    // contiguous at x[p]..x[p+254]: no index wrap, fixed offsets.
    static float x[2*255] = { 0.0f };
    static uint32_t p = 0;
    if (p == 0)
    {
      p = 255;
    }
    p--;
    x[p] = sample;
    x[p+255] = sample;
    const float *w = &x[p];
    float acc = 0;
    __mac_pair(0, 254, -0.000051f);
    __mac_pair(1, 253, -0.000052f);
    __mac_pair(2, 252, -0.000039f);
    __mac_pair(3, 251, -0.000011f);
    __mac_pair(4, 250, 0.000027f);
    __mac_pair(5, 249, 0.000067f);
    __mac_pair(6, 248, 0.000097f);
    __mac_pair(7, 247, 0.000109f);
    __mac_pair(8, 246, 0.000094f);
    __mac_pair(9, 245, 0.000051f);
    __mac_pair(10, 244, -0.000013f);
    __mac_pair(11, 243, -0.000086f);
    __mac_pair(12, 242, -0.00015f);
    __mac_pair(13, 241, -0.000186f);
    __mac_pair(14, 240, -0.000181f);
    __mac_pair(15, 239, -0.000129f);
    __mac_pair(16, 238, -0.000036f);
    __mac_pair(17, 237, 0.00008f);
    __mac_pair(18, 236, 0.000194f);
    __mac_pair(19, 235, 0.000276f);
    __mac_pair(20, 234, 0.000301f);
    __mac_pair(21, 233, 0.000254f);
    __mac_pair(22, 232, 0.000137f);
    __mac_pair(23, 231, -0.00003f);
    __mac_pair(24, 230, -0.000211f);
    __mac_pair(25, 229, -0.000364f);
    __mac_pair(26, 228, -0.000446f);
    __mac_pair(27, 227, -0.000428f);
    __mac_pair(28, 226, -0.000302f);
    __mac_pair(29, 225, -0.000087f);
    __mac_pair(30, 224, 0.000174f);
    __mac_pair(31, 223, 0.000424f);
    __mac_pair(32, 222, 0.000598f);
    __mac_pair(33, 221, 0.000646f);
    __mac_pair(34, 220, 0.000541f);
    __mac_pair(35, 219, 0.000292f);
    __mac_pair(36, 218, -0.000054f);
    __mac_pair(37, 217, -0.000424f);
    __mac_pair(38, 216, -0.000729f);
    __mac_pair(39, 215, -0.000889f);
    __mac_pair(40, 214, -0.000849f);
    __mac_pair(41, 213, -0.000599f);
    __mac_pair(42, 212, -0.00018f);
    __mac_pair(43, 211, 0.000325f);
    __mac_pair(44, 210, 0.000799f);
    __mac_pair(45, 209, 0.001126f);
    __mac_pair(46, 208, 0.001212f);
    __mac_pair(47, 207, 0.001013f);
    __mac_pair(48, 206, 0.000552f);
    __mac_pair(49, 205, -0.000085f);
    __mac_pair(50, 204, -0.000758f);
    __mac_pair(51, 203, -0.00131f);
    __mac_pair(52, 202, -0.001595f);
    __mac_pair(53, 201, -0.001522f);
    __mac_pair(54, 200, -0.001077f);
    __mac_pair(55, 199, -0.000335f);
    __mac_pair(56, 198, 0.000551f);
    __mac_pair(57, 197, 0.001379f);
    __mac_pair(58, 196, 0.001947f);
    __mac_pair(59, 195, 0.002095f);
    __mac_pair(60, 194, 0.001754f);
    __mac_pair(61, 193, 0.000964f);
    __mac_pair(62, 192, -0.00012f);
    __mac_pair(63, 191, -0.001264f);
    __mac_pair(64, 190, -0.002198f);
    __mac_pair(65, 189, -0.002681f);
    __mac_pair(66, 188, -0.002561f);
    __mac_pair(67, 187, -0.001821f);
    __mac_pair(68, 186, -0.000587f);
    __mac_pair(69, 185, 0.000884f);
    __mac_pair(70, 184, 0.002259f);
    __mac_pair(71, 183, 0.003202f);
    __mac_pair(72, 182, 0.003455f);
    __mac_pair(73, 181, 0.002902f);
    __mac_pair(74, 180, 0.001615f);
    __mac_pair(75, 179, -0.000157f);
    __mac_pair(76, 178, -0.002029f);
    __mac_pair(77, 177, -0.00356f);
    __mac_pair(78, 176, -0.004361f);
    __mac_pair(79, 175, -0.004184f);
    __mac_pair(80, 174, -0.002996f);
    __mac_pair(81, 173, -0.001001f);
    __mac_pair(82, 172, 0.001386f);
    __mac_pair(83, 171, 0.003629f);
    __mac_pair(84, 170, 0.005181f);
    __mac_pair(85, 169, 0.005619f);
    __mac_pair(86, 168, 0.004751f);
    __mac_pair(87, 167, 0.002682f);
    __mac_pair(88, 166, -0.000192f);
    __mac_pair(89, 165, -0.003251f);
    __mac_pair(90, 164, -0.005781f);
    __mac_pair(91, 163, -0.007138f);
    __mac_pair(92, 162, -0.006902f);
    __mac_pair(93, 161, -0.004996f);
    __mac_pair(94, 160, -0.001735f);
    __mac_pair(95, 159, 0.00222f);
    __mac_pair(96, 158, 0.005989f);
    __mac_pair(97, 157, 0.008657f);
    __mac_pair(98, 156, 0.00949f);
    __mac_pair(99, 155, 0.008124f);
    __mac_pair(100, 154, 0.004679f);
    __mac_pair(101, 153, -0.000221f);
    __mac_pair(102, 152, -0.005549f);
    __mac_pair(103, 151, -0.010079f);
    __mac_pair(104, 150, -0.012649f);
    __mac_pair(105, 149, -0.012438f);
    __mac_pair(106, 148, -0.009194f);
    __mac_pair(107, 147, -0.003348f);
    __mac_pair(108, 146, 0.00401f);
    __mac_pair(109, 145, 0.011309f);
    __mac_pair(110, 144, 0.0168f);
    __mac_pair(111, 143, 0.018929f);
    __mac_pair(112, 142, 0.016713f);
    __mac_pair(113, 141, 0.010029f);
    __mac_pair(114, 140, -0.00024f);
    __mac_pair(115, 139, -0.01226f);
    __mac_pair(116, 138, -0.023497f);
    __mac_pair(117, 137, -0.031128f);
    __mac_pair(118, 136, -0.032559f);
    __mac_pair(119, 135, -0.025935f);
    __mac_pair(120, 134, -0.010561f);
    __mac_pair(121, 133, 0.012861f);
    __mac_pair(122, 132, 0.042231f);
    __mac_pair(123, 131, 0.074304f);
    __mac_pair(124, 130, 0.105149f);
    __mac_pair(125, 129, 0.130759f);
    __mac_pair(126, 128, 0.147685f);
    acc += (0.1536f)*w[127];
    return acc;
  }

  static const float __not_in_flash_func(lpf_2600f_rx)(const float sample)
  {
    // 31250
    // 2600 Hz
    // att: 60dB
    // 255 taps
    // symmetric: 255 taps as 127 pairs + centre tap. Each sample is
    // written twice, 255 apart, so the newest 255 samples are always
    // contiguous at x[p]..x[p+254]: no index wrap, fixed offsets.
    static float x[2*255] = { 0.0f };
    static uint32_t p = 0;
    if (p == 0)
    {
      p = 255;
    }
    p--;
    x[p] = sample;
    x[p+255] = sample;
    const float *w = &x[p];
    float acc = 0;
    __mac_pair(0, 254, -0.000021f);
    __mac_pair(1, 253, 0.000006f);
    __mac_pair(2, 252, 0.000039f);
    __mac_pair(3, 251, 0.000067f);
    __mac_pair(4, 250, 0.000082f);
    __mac_pair(5, 249, 0.000074f);
    __mac_pair(6, 248, 0.000041f);
    __mac_pair(7, 247, -0.000011f);
    __mac_pair(8, 246, -0.000071f);
    __mac_pair(9, 245, -0.000122f);
    __mac_pair(10, 244, -0.000145f);
    __mac_pair(11, 243, -0.000129f);
    __mac_pair(12, 242, -0.000071f);
    __mac_pair(13, 241, 0.000018f);
    __mac_pair(14, 240, 0.000116f);
    __mac_pair(15, 239, 0.000197f);
    __mac_pair(16, 238, 0.000232f);
    __mac_pair(17, 237, 0.000204f);
    __mac_pair(18, 236, 0.000112f);
    __mac_pair(19, 235, -0.000026f);
    __mac_pair(20, 234, -0.000177f);
    __mac_pair(21, 233, -0.000297f);
    __mac_pair(22, 232, -0.000348f);
    __mac_pair(23, 231, -0.000305f);
    __mac_pair(24, 230, -0.000168f);
    __mac_pair(25, 229, 0.000036f);
    __mac_pair(26, 228, 0.000255f);
    __mac_pair(27, 227, 0.000428f);
    __mac_pair(28, 226, 0.000499f);
    __mac_pair(29, 225, 0.000435f);
    __mac_pair(30, 224, 0.00024f);
    __mac_pair(31, 223, -0.000048f);
    __mac_pair(32, 222, -0.000354f);
    __mac_pair(33, 221, -0.000594f);
    __mac_pair(34, 220, -0.000691f);
    __mac_pair(35, 219, -0.000602f);
    __mac_pair(36, 218, -0.000332f);
    __mac_pair(37, 217, 0.000061f);
    __mac_pair(38, 216, 0.000477f);
    __mac_pair(39, 215, 0.000802f);
    __mac_pair(40, 214, 0.000932f);
    __mac_pair(41, 213, 0.000811f);
    __mac_pair(42, 212, 0.000449f);
    __mac_pair(43, 211, -0.000076f);
    __mac_pair(44, 210, -0.000629f);
    __mac_pair(45, 209, -0.001058f);
    __mac_pair(46, 208, -0.001229f);
    __mac_pair(47, 207, -0.00107f);
    __mac_pair(48, 206, -0.000594f);
    __mac_pair(49, 205, 0.000092f);
    __mac_pair(50, 204, 0.000814f);
    __mac_pair(51, 203, 0.001373f);
    __mac_pair(52, 202, 0.001595f);
    __mac_pair(53, 201, 0.001389f);
    __mac_pair(54, 200, 0.000775f);
    __mac_pair(55, 199, -0.000109f);
    __mac_pair(56, 198, -0.001038f);
    __mac_pair(57, 197, -0.001755f);
    __mac_pair(58, 196, -0.00204f);
    __mac_pair(59, 195, -0.001778f);
    __mac_pair(60, 194, -0.000997f);
    __mac_pair(61, 193, 0.000127f);
    __mac_pair(62, 192, 0.001308f);
    __mac_pair(63, 191, 0.002219f);
    __mac_pair(64, 190, 0.002583f);
    __mac_pair(65, 189, 0.002255f);
    __mac_pair(66, 188, 0.001271f);
    __mac_pair(67, 187, -0.000146f);
    __mac_pair(68, 186, -0.001633f);
    __mac_pair(69, 185, -0.002782f);
    __mac_pair(70, 184, -0.003245f);
    __mac_pair(71, 183, -0.002839f);
    __mac_pair(72, 182, -0.001609f);
    __mac_pair(73, 181, 0.000164f);
    __mac_pair(74, 180, 0.002029f);
    __mac_pair(75, 179, 0.003472f);
    __mac_pair(76, 178, 0.004059f);
    __mac_pair(77, 177, 0.00356f);
    __mac_pair(78, 176, 0.002031f);
    __mac_pair(79, 175, -0.000183f);
    __mac_pair(80, 174, -0.002516f);
    __mac_pair(81, 173, -0.004328f);
    __mac_pair(82, 172, -0.005075f);
    __mac_pair(83, 171, -0.004466f);
    __mac_pair(84, 170, -0.002565f);
    __mac_pair(85, 169, 0.0002f);
    __mac_pair(86, 168, 0.003127f);
    __mac_pair(87, 167, 0.005413f);
    __mac_pair(88, 166, 0.006372f);
    __mac_pair(89, 165, 0.005631f);
    __mac_pair(90, 164, 0.003259f);
    __mac_pair(91, 163, -0.000216f);
    __mac_pair(92, 162, -0.003918f);
    __mac_pair(93, 161, -0.006835f);
    __mac_pair(94, 160, -0.008088f);
    __mac_pair(95, 159, -0.007188f);
    __mac_pair(96, 158, -0.004199f);
    __mac_pair(97, 157, 0.000231f);
    __mac_pair(98, 156, 0.004994f);
    __mac_pair(99, 155, 0.008795f);
    __mac_pair(100, 154, 0.010485f);
    __mac_pair(101, 153, 0.009391f);
    __mac_pair(102, 152, 0.005549f);
    __mac_pair(103, 151, -0.000243f);
    __mac_pair(104, 150, -0.006569f);
    __mac_pair(105, 149, -0.011718f);
    __mac_pair(106, 148, -0.014124f);
    __mac_pair(107, 147, -0.012803f);
    __mac_pair(108, 146, -0.007688f);
    __mac_pair(109, 145, 0.000253f);
    __mac_pair(110, 144, 0.00916f);
    __mac_pair(111, 143, 0.016666f);
    __mac_pair(112, 142, 0.020472f);
    __mac_pair(113, 141, 0.018954f);
    __mac_pair(114, 140, 0.011692f);
    __mac_pair(115, 139, -0.000261f);
    __mac_pair(116, 138, -0.014419f);
    __mac_pair(117, 137, -0.027262f);
    __mac_pair(118, 136, -0.034914f);
    __mac_pair(119, 135, -0.033976f);
    __mac_pair(120, 134, -0.02233f);
    __mac_pair(121, 133, 0.000265f);
    __mac_pair(122, 132, 0.031935f);
    __mac_pair(123, 131, 0.068874f);
    __mac_pair(124, 130, 0.105951f);
    __mac_pair(125, 129, 0.137611f);
    __mac_pair(126, 128, 0.158899f);
    acc += (0.1664f)*w[127];
    return acc;
  }

  static const float __not_in_flash_func(lpf_2800f_rx)(const float sample)
  {
    // 31250
    // 2800 Hz
    // att: 60dB
    // 255 taps
    // symmetric: 255 taps as 127 pairs + centre tap. Each sample is
    // written twice, 255 apart, so the newest 255 samples are always
    // contiguous at x[p]..x[p+254]: no index wrap, fixed offsets.
    static float x[2*255] = { 0.0f };
    static uint32_t p = 0;
    if (p == 0)
    {
      p = 255;
    }
    p--;
    x[p] = sample;
    x[p+255] = sample;
    const float *w = &x[p];
    float acc = 0;
    __mac_pair(0, 254, 0.000035f);
    __mac_pair(1, 253, 0.000056f);
    __mac_pair(2, 252, 0.000062f);
    __mac_pair(3, 251, 0.000047f);
    __mac_pair(4, 250, 0.000011f);
    __mac_pair(5, 249, -0.000038f);
    __mac_pair(6, 248, -0.000085f);
    __mac_pair(7, 247, -0.000111f);
    __mac_pair(8, 246, -0.000104f);
    __mac_pair(9, 245, -0.000059f);
    __mac_pair(10, 244, 0.000015f);
    __mac_pair(11, 243, 0.000098f);
    __mac_pair(12, 242, 0.000162f);
    __mac_pair(13, 241, 0.000181f);
    __mac_pair(14, 240, 0.000142f);
    __mac_pair(15, 239, 0.000048f);
    __mac_pair(16, 238, -0.000078f);
    __mac_pair(17, 237, -0.000197f);
    __mac_pair(18, 236, -0.000267f);
    __mac_pair(19, 235, -0.000257f);
    __mac_pair(20, 234, -0.00016f);
    __mac_pair(21, 233, 0.000005f);
    __mac_pair(22, 232, 0.000191f);
    __mac_pair(23, 231, 0.000338f);
    __mac_pair(24, 230, 0.000392f);
    __mac_pair(25, 229, 0.000323f);
    __mac_pair(26, 228, 0.000137f);
    __mac_pair(27, 227, -0.000118f);
    __mac_pair(28, 226, -0.000364f);
    __mac_pair(29, 225, -0.00052f);
    __mac_pair(30, 224, -0.000522f);
    __mac_pair(31, 223, -0.000352f);
    __mac_pair(32, 222, -0.000047f);
    __mac_pair(33, 221, 0.000308f);
    __mac_pair(34, 220, 0.000601f);
    __mac_pair(35, 219, 0.000729f);
    __mac_pair(36, 218, 0.000631f);
    __mac_pair(37, 217, 0.000316f);
    __mac_pair(38, 216, -0.000136f);
    __mac_pair(39, 215, -0.00059f);
    __mac_pair(40, 214, -0.000897f);
    __mac_pair(41, 213, -0.000942f);
    __mac_pair(42, 212, -0.000684f);
    __mac_pair(43, 211, -0.000178f);
    __mac_pair(44, 210, 0.000435f);
    __mac_pair(45, 209, 0.000965f);
    __mac_pair(46, 208, 0.001231f);
    __mac_pair(47, 207, 0.001121f);
    __mac_pair(48, 206, 0.000637f);
    __mac_pair(49, 205, -0.000099f);
    __mac_pair(50, 204, -0.000869f);
    __mac_pair(51, 203, -0.001426f);
    __mac_pair(52, 202, -0.00157f);
    __mac_pair(53, 201, -0.001217f);
    __mac_pair(54, 200, -0.00044f);
    __mac_pair(55, 199, 0.000546f);
    __mac_pair(56, 198, 0.00144f);
    __mac_pair(57, 197, 0.001944f);
    __mac_pair(58, 196, 0.001862f);
    __mac_pair(59, 195, 0.001171f);
    __mac_pair(60, 194, 0.000044f);
    __mac_pair(61, 193, -0.001189f);
    __mac_pair(62, 192, -0.002139f);
    __mac_pair(63, 191, -0.002476f);
    __mac_pair(64, 190, -0.002042f);
    __mac_pair(65, 189, -0.000914f);
    __mac_pair(66, 188, 0.000599f);
    __mac_pair(67, 187, 0.002038f);
    __mac_pair(68, 186, 0.002934f);
    __mac_pair(69, 185, 0.002956f);
    __mac_pair(70, 184, 0.002026f);
    __mac_pair(71, 183, 0.000372f);
    __mac_pair(72, 182, -0.00153f);
    __mac_pair(73, 181, -0.003088f);
    __mac_pair(74, 180, -0.003772f);
    __mac_pair(75, 179, -0.003295f);
    __mac_pair(76, 178, -0.001721f);
    __mac_pair(77, 177, 0.000528f);
    __mac_pair(78, 176, 0.002781f);
    __mac_pair(79, 175, 0.004312f);
    __mac_pair(80, 174, 0.004574f);
    __mac_pair(81, 173, 0.003385f);
    __mac_pair(82, 172, 0.001014f);
    __mac_pair(83, 171, -0.001867f);
    __mac_pair(84, 170, -0.004372f);
    __mac_pair(85, 169, -0.005666f);
    __mac_pair(86, 168, -0.005238f);
    __mac_pair(87, 167, -0.00309f);
    __mac_pair(88, 166, 0.000224f);
    __mac_pair(89, 165, 0.003732f);
    __mac_pair(90, 164, 0.006321f);
    __mac_pair(91, 163, 0.007085f);
    __mac_pair(92, 162, 0.005627f);
    __mac_pair(93, 161, 0.002233f);
    __mac_pair(94, 160, -0.002169f);
    __mac_pair(95, 159, -0.006248f);
    __mac_pair(96, 158, -0.008664f);
    __mac_pair(97, 157, -0.008492f);
    __mac_pair(98, 156, -0.005557f);
    __mac_pair(99, 155, -0.000554f);
    __mac_pair(100, 154, 0.005098f);
    __mac_pair(101, 153, 0.009639f);
    __mac_pair(102, 152, 0.011496f);
    __mac_pair(103, 151, 0.009802f);
    __mac_pair(104, 150, 0.00474f);
    __mac_pair(105, 149, -0.00241f);
    __mac_pair(106, 148, -0.009566f);
    __mac_pair(107, 147, -0.014413f);
    __mac_pair(108, 146, -0.015113f);
    __mac_pair(109, 145, -0.01093f);
    __mac_pair(110, 144, -0.002597f);
    __mac_pair(111, 143, 0.007739f);
    __mac_pair(112, 142, 0.017005f);
    __mac_pair(113, 141, 0.022029f);
    __mac_pair(114, 140, 0.020501f);
    __mac_pair(115, 139, 0.011799f);
    __mac_pair(116, 138, -0.002565f);
    __mac_pair(117, 137, -0.019046f);
    __mac_pair(118, 136, -0.032746f);
    __mac_pair(119, 135, -0.038532f);
    __mac_pair(120, 134, -0.032343f);
    __mac_pair(121, 133, -0.012346f);
    __mac_pair(122, 132, 0.020351f);
    __mac_pair(123, 131, 0.061665f);
    __mac_pair(124, 130, 0.105213f);
    __mac_pair(125, 129, 0.143574f);
    __mac_pair(126, 128, 0.169856f);
    acc += (0.1792f)*w[127];
    return acc;
  }

  static const float __not_in_flash_func(lpf_3000f_rx)(const float sample)
  {
    // 31250
    // 3000 Hz
    // att: 60dB
    // 255 taps
    // symmetric: 255 taps as 127 pairs + centre tap. Each sample is
    // written twice, 255 apart, so the newest 255 samples are always
    // contiguous at x[p]..x[p+254]: no index wrap, fixed offsets.
    static float x[2*255] = { 0.0f };
    static uint32_t p = 0;
    if (p == 0)
    {
      p = 255;
    }
    p--;
    x[p] = sample;
    x[p+255] = sample;
    const float *w = &x[p];
    float acc = 0;
    __mac_pair(0, 254, 0.000048f);
    __mac_pair(1, 253, 0.000033f);
    __mac_pair(3, 251, -0.000042f);
    __mac_pair(4, 250, -0.000077f);
    __mac_pair(5, 249, -0.000089f);
    __mac_pair(6, 248, -0.000067f);
    __mac_pair(7, 247, -0.000014f);
    __mac_pair(8, 246, 0.000056f);
    __mac_pair(9, 245, 0.000118f);
    __mac_pair(10, 244, 0.000145f);
    __mac_pair(11, 243, 0.00012f);
    __mac_pair(12, 242, 0.000043f);
    __mac_pair(13, 241, -0.000064f);
    __mac_pair(14, 240, -0.000164f);
    __mac_pair(15, 239, -0.000217f);
    __mac_pair(16, 238, -0.000194f);
    __mac_pair(17, 237, -0.000092f);
    __mac_pair(18, 236, 0.00006f);
    __mac_pair(19, 235, 0.000212f);
    __mac_pair(20, 234, 0.000304f);
    __mac_pair(21, 233, 0.000293f);
    __mac_pair(22, 232, 0.000168f);
    __mac_pair(23, 231, -0.000037f);
    __mac_pair(24, 230, -0.000256f);
    __mac_pair(25, 229, -0.000406f);
    __mac_pair(26, 228, -0.000421f);
    __mac_pair(27, 227, -0.000278f);
    __mac_pair(28, 226, -0.000013f);
    __mac_pair(29, 225, 0.000289f);
    __mac_pair(30, 224, 0.000518f);
    __mac_pair(31, 223, 0.000578f);
    __mac_pair(32, 222, 0.000427f);
    __mac_pair(33, 221, 0.000099f);
    __mac_pair(34, 220, -0.000303f);
    __mac_pair(35, 219, -0.000635f);
    __mac_pair(36, 218, -0.000765f);
    __mac_pair(37, 217, -0.000622f);
    __mac_pair(38, 216, -0.000231f);
    __mac_pair(39, 215, 0.000286f);
    __mac_pair(40, 214, 0.000749f);
    __mac_pair(41, 213, 0.000979f);
    __mac_pair(42, 212, 0.000867f);
    __mac_pair(43, 211, 0.000421f);
    __mac_pair(44, 210, -0.000225f);
    __mac_pair(45, 209, -0.000849f);
    __mac_pair(46, 208, -0.001216f);
    __mac_pair(47, 207, -0.001166f);
    __mac_pair(48, 206, -0.000678f);
    __mac_pair(49, 205, 0.000106f);
    __mac_pair(50, 204, 0.000921f);
    __mac_pair(51, 203, 0.001468f);
    __mac_pair(52, 202, 0.00152f);
    __mac_pair(53, 201, 0.001013f);
    __mac_pair(54, 200, 0.000087f);
    __mac_pair(55, 199, -0.00095f);
    __mac_pair(56, 198, -0.001725f);
    __mac_pair(57, 197, -0.001928f);
    __mac_pair(58, 196, -0.001436f);
    __mac_pair(59, 195, -0.000372f);
    __mac_pair(60, 194, 0.000917f);
    __mac_pair(61, 193, 0.001974f);
    __mac_pair(62, 192, 0.002389f);
    __mac_pair(63, 191, 0.001957f);
    __mac_pair(64, 190, 0.000768f);
    __mac_pair(65, 189, -0.000798f);
    __mac_pair(66, 188, -0.002196f);
    __mac_pair(67, 187, -0.002895f);
    __mac_pair(68, 186, -0.002584f);
    __mac_pair(69, 185, -0.001296f);
    __mac_pair(70, 184, 0.000569f);
    __mac_pair(71, 183, 0.00237f);
    __mac_pair(72, 182, 0.003439f);
    __mac_pair(73, 181, 0.003326f);
    __mac_pair(74, 180, 0.001981f);
    __mac_pair(75, 179, -0.000197f);
    __mac_pair(76, 178, -0.00247f);
    __mac_pair(77, 177, -0.00401f);
    __mac_pair(78, 176, -0.004195f);
    __mac_pair(79, 175, -0.002851f);
    __mac_pair(80, 174, -0.000355f);
    __mac_pair(81, 173, 0.002464f);
    __mac_pair(82, 172, 0.004595f);
    __mac_pair(83, 171, 0.005202f);
    __mac_pair(84, 170, 0.003943f);
    __mac_pair(85, 169, 0.001135f);
    __mac_pair(86, 168, -0.002311f);
    __mac_pair(87, 167, -0.00518f);
    __mac_pair(88, 166, -0.006371f);
    __mac_pair(89, 165, -0.005312f);
    __mac_pair(90, 164, -0.002212f);
    __mac_pair(91, 163, 0.001957f);
    __mac_pair(92, 162, 0.005748f);
    __mac_pair(93, 161, 0.007738f);
    __mac_pair(94, 160, 0.007041f);
    __mac_pair(95, 159, 0.003686f);
    __mac_pair(96, 158, -0.001321f);
    __mac_pair(97, 157, -0.006284f);
    __mac_pair(98, 156, -0.00937f);
    __mac_pair(99, 155, -0.009272f);
    __mac_pair(100, 154, -0.00573f);
    __mac_pair(101, 153, 0.000276f);
    __mac_pair(102, 152, 0.006771f);
    __mac_pair(103, 151, 0.011405f);
    __mac_pair(104, 150, 0.012276f);
    __mac_pair(105, 149, 0.008665f);
    __mac_pair(106, 148, 0.001418f);
    __mac_pair(107, 147, -0.007193f);
    __mac_pair(108, 146, -0.014136f);
    __mac_pair(109, 145, -0.016632f);
    __mac_pair(110, 144, -0.013187f);
    __mac_pair(111, 143, -0.004283f);
    __mac_pair(112, 142, 0.007537f);
    __mac_pair(113, 141, 0.018304f);
    __mac_pair(114, 140, 0.023833f);
    __mac_pair(115, 139, 0.021163f);
    __mac_pair(116, 138, 0.009783f);
    __mac_pair(117, 137, -0.007791f);
    __mac_pair(118, 136, -0.026335f);
    __mac_pair(119, 135, -0.039134f);
    __mac_pair(120, 134, -0.039809f);
    __mac_pair(121, 133, -0.024242f);
    __mac_pair(122, 132, 0.007947f);
    __mac_pair(123, 131, 0.052865f);
    __mac_pair(124, 130, 0.102946f);
    __mac_pair(125, 129, 0.148609f);
    __mac_pair(126, 128, 0.180539f);
    acc += (0.192f)*w[127];
    return acc;
  }

  static const float __not_in_flash_func(bpf_700f)(const float sample)
  {
    // 31250
    // att: 60dB
    // Lo: 600
    // Hi: 800
    // symmetric: 255 taps as 127 pairs + centre tap. Each sample is
    // written twice, 255 apart, so the newest 255 samples are always
    // contiguous at x[p]..x[p+254]: no index wrap, fixed offsets.
    static float x[2*255] = { 0.0f };
    static uint32_t p = 0;
    if (p == 0)
    {
      p = 255;
    }
    p--;
    x[p] = sample;
    x[p+255] = sample;
    const float *w = &x[p];
    float acc = 0;
    __mac_pair(0, 254, 0.000032f);
    __mac_pair(1, 253, 0.000029f);
    __mac_pair(2, 252, 0.000024f);
    __mac_pair(3, 251, 0.000015f);
    __mac_pair(4, 250, 0.000003f);
    __mac_pair(5, 249, -0.000013f);
    __mac_pair(6, 248, -0.000032f);
    __mac_pair(7, 247, -0.000056f);
    __mac_pair(8, 246, -0.000084f);
    __mac_pair(9, 245, -0.000116f);
    __mac_pair(10, 244, -0.00015f);
    __mac_pair(11, 243, -0.000187f);
    __mac_pair(12, 242, -0.000225f);
    __mac_pair(13, 241, -0.000264f);
    __mac_pair(14, 240, -0.000301f);
    __mac_pair(15, 239, -0.000336f);
    __mac_pair(16, 238, -0.000367f);
    __mac_pair(17, 237, -0.000391f);
    __mac_pair(18, 236, -0.000408f);
    __mac_pair(19, 235, -0.000414f);
    __mac_pair(20, 234, -0.000409f);
    __mac_pair(21, 233, -0.000391f);
    __mac_pair(22, 232, -0.000358f);
    __mac_pair(23, 231, -0.00031f);
    __mac_pair(24, 230, -0.000244f);
    __mac_pair(25, 229, -0.000162f);
    __mac_pair(26, 228, -0.000062f);
    __mac_pair(27, 227, 0.000054f);
    __mac_pair(28, 226, 0.000185f);
    __mac_pair(29, 225, 0.000329f);
    __mac_pair(30, 224, 0.000485f);
    __mac_pair(31, 223, 0.000648f);
    __mac_pair(32, 222, 0.000816f);
    __mac_pair(33, 221, 0.000984f);
    __mac_pair(34, 220, 0.001148f);
    __mac_pair(35, 219, 0.001302f);
    __mac_pair(36, 218, 0.001441f);
    __mac_pair(37, 217, 0.00156f);
    __mac_pair(38, 216, 0.001654f);
    __mac_pair(39, 215, 0.001717f);
    __mac_pair(40, 214, 0.001744f);
    __mac_pair(41, 213, 0.001731f);
    __mac_pair(42, 212, 0.001675f);
    __mac_pair(43, 211, 0.001572f);
    __mac_pair(44, 210, 0.00142f);
    __mac_pair(45, 209, 0.001219f);
    __mac_pair(46, 208, 0.000969f);
    __mac_pair(47, 207, 0.000672f);
    __mac_pair(48, 206, 0.000331f);
    __mac_pair(49, 205, -0.000049f);
    __mac_pair(50, 204, -0.000463f);
    __mac_pair(51, 203, -0.000902f);
    __mac_pair(52, 202, -0.001358f);
    __mac_pair(53, 201, -0.001822f);
    __mac_pair(54, 200, -0.002282f);
    __mac_pair(55, 199, -0.002727f);
    __mac_pair(56, 198, -0.003146f);
    __mac_pair(57, 197, -0.003526f);
    __mac_pair(58, 196, -0.003855f);
    __mac_pair(59, 195, -0.004122f);
    __mac_pair(60, 194, -0.004315f);
    __mac_pair(61, 193, -0.004426f);
    __mac_pair(62, 192, -0.004446f);
    __mac_pair(63, 191, -0.004368f);
    __mac_pair(64, 190, -0.004187f);
    __mac_pair(65, 189, -0.003901f);
    __mac_pair(66, 188, -0.003511f);
    __mac_pair(67, 187, -0.003019f);
    __mac_pair(68, 186, -0.002429f);
    __mac_pair(69, 185, -0.00175f);
    __mac_pair(70, 184, -0.000992f);
    __mac_pair(71, 183, -0.000168f);
    __mac_pair(72, 182, 0.000706f);
    __mac_pair(73, 181, 0.001615f);
    __mac_pair(74, 180, 0.002538f);
    __mac_pair(75, 179, 0.003456f);
    __mac_pair(76, 178, 0.004347f);
    __mac_pair(77, 177, 0.005191f);
    __mac_pair(78, 176, 0.005965f);
    __mac_pair(79, 175, 0.006649f);
    __mac_pair(80, 174, 0.007224f);
    __mac_pair(81, 173, 0.007672f);
    __mac_pair(82, 172, 0.007977f);
    __mac_pair(83, 171, 0.008126f);
    __mac_pair(84, 170, 0.008109f);
    __mac_pair(85, 169, 0.00792f);
    __mac_pair(86, 168, 0.007556f);
    __mac_pair(87, 167, 0.007018f);
    __mac_pair(88, 166, 0.006311f);
    __mac_pair(89, 165, 0.005446f);
    __mac_pair(90, 164, 0.004435f);
    __mac_pair(91, 163, 0.003295f);
    __mac_pair(92, 162, 0.002047f);
    __mac_pair(93, 161, 0.000715f);
    __mac_pair(94, 160, -0.000676f);
    __mac_pair(95, 159, -0.002096f);
    __mac_pair(96, 158, -0.003515f);
    __mac_pair(97, 157, -0.004902f);
    __mac_pair(98, 156, -0.006227f);
    __mac_pair(99, 155, -0.00746f);
    __mac_pair(100, 154, -0.00857f);
    __mac_pair(101, 153, -0.009531f);
    __mac_pair(102, 152, -0.010319f);
    __mac_pair(103, 151, -0.010912f);
    __mac_pair(104, 150, -0.011294f);
    __mac_pair(105, 149, -0.011452f);
    __mac_pair(106, 148, -0.011378f);
    __mac_pair(107, 147, -0.011068f);
    __mac_pair(108, 146, -0.010526f);
    __mac_pair(109, 145, -0.009759f);
    __mac_pair(110, 144, -0.008779f);
    __mac_pair(111, 143, -0.007604f);
    __mac_pair(112, 142, -0.006257f);
    __mac_pair(113, 141, -0.004763f);
    __mac_pair(114, 140, -0.003153f);
    __mac_pair(115, 139, -0.00146f);
    __mac_pair(116, 138, 0.000282f);
    __mac_pair(117, 137, 0.002035f);
    __mac_pair(118, 136, 0.003763f);
    __mac_pair(119, 135, 0.005429f);
    __mac_pair(120, 134, 0.006996f);
    __mac_pair(121, 133, 0.008432f);
    __mac_pair(122, 132, 0.009704f);
    __mac_pair(123, 131, 0.010785f);
    __mac_pair(124, 130, 0.011652f);
    __mac_pair(125, 129, 0.012285f);
    __mac_pair(126, 128, 0.012671f);
    acc += (0.0128f)*w[127];
    return acc;
  }

  static const float __not_in_flash_func(lpf_fs8f_rx1)(const float sample)
  {
    // 31250 (31248)
    // 3906 Hz
    // att: 60dB
    // 127 taps
    // symmetric: 127 taps as 63 pairs + centre tap. Each sample is
    // written twice, 127 apart, so the newest 127 samples are always
    // contiguous at x[p]..x[p+126]: no index wrap, fixed offsets.
    static float x[2*127] = { 0.0f };
    static uint32_t p = 0;
    if (p == 0)
    {
      p = 127;
    }
    p--;
    x[p] = sample;
    x[p+127] = sample;
    const float *w = &x[p];
    float acc = 0;
    __mac_pair(0, 126, -0.000073f);
    __mac_pair(1, 125, -0.000133f);
    __mac_pair(2, 124, -0.000118f);
    __mac_pair(4, 122, 0.000175f);
    __mac_pair(5, 121, 0.000296f);
    __mac_pair(6, 120, 0.000247f);
    __mac_pair(8, 118, -0.000335f);
    __mac_pair(9, 117, -0.000546f);
    __mac_pair(10, 116, -0.000442f);
    __mac_pair(12, 114, 0.000571f);
    __mac_pair(13, 113, 0.00091f);
    __mac_pair(14, 112, 0.000723f);
    __mac_pair(16, 110, -0.000901f);
    __mac_pair(17, 109, -0.001417f);
    __mac_pair(18, 108, -0.00111f);
    __mac_pair(20, 106, 0.001352f);
    __mac_pair(21, 105, 0.002102f);
    __mac_pair(22, 104, 0.001631f);
    __mac_pair(24, 102, -0.001951f);
    __mac_pair(25, 101, -0.003009f);
    __mac_pair(26, 100, -0.002317f);
    __mac_pair(28, 98, 0.002736f);
    __mac_pair(29, 97, 0.004196f);
    __mac_pair(30, 96, 0.003214f);
    __mac_pair(32, 94, -0.003759f);
    __mac_pair(33, 93, -0.005743f);
    __mac_pair(34, 92, -0.004383f);
    __mac_pair(36, 90, 0.005098f);
    __mac_pair(37, 89, 0.007772f);
    __mac_pair(38, 88, 0.005923f);
    __mac_pair(40, 86, -0.00688f);
    __mac_pair(41, 85, -0.010491f);
    __mac_pair(42, 84, -0.008003f);
    __mac_pair(44, 82, 0.009337f);
    __mac_pair(45, 81, 0.014289f);
    __mac_pair(46, 80, 0.010952f);
    __mac_pair(48, 78, -0.012952f);
    __mac_pair(49, 77, -0.020005f);
    __mac_pair(50, 76, -0.015508f);
    __mac_pair(52, 74, 0.018914f);
    __mac_pair(53, 73, 0.02983f);
    __mac_pair(54, 72, 0.023729f);
    __mac_pair(56, 70, -0.03115f);
    __mac_pair(57, 69, -0.05183f);
    __mac_pair(58, 68, -0.044294f);
    __mac_pair(60, 66, 0.074591f);
    __mac_pair(61, 65, 0.158744f);
    __mac_pair(62, 64, 0.224934f);
    acc += (0.25f)*w[63];
    return acc;
  }

  static const float __not_in_flash_func(lpf_fs8f_rx2)(const float sample)
  {
    // 31250 (31248)
    // 3906 Hz
    // att: 60dB
    // 127 taps
    // symmetric: 127 taps as 63 pairs + centre tap. Each sample is
    // written twice, 127 apart, so the newest 127 samples are always
    // contiguous at x[p]..x[p+126]: no index wrap, fixed offsets.
    static float x[2*127] = { 0.0f };
    static uint32_t p = 0;
    if (p == 0)
    {
      p = 127;
    }
    p--;
    x[p] = sample;
    x[p+127] = sample;
    const float *w = &x[p];
    float acc = 0;
    __mac_pair(0, 126, -0.000073f);
    __mac_pair(1, 125, -0.000133f);
    __mac_pair(2, 124, -0.000118f);
    __mac_pair(4, 122, 0.000175f);
    __mac_pair(5, 121, 0.000296f);
    __mac_pair(6, 120, 0.000247f);
    __mac_pair(8, 118, -0.000335f);
    __mac_pair(9, 117, -0.000546f);
    __mac_pair(10, 116, -0.000442f);
    __mac_pair(12, 114, 0.000571f);
    __mac_pair(13, 113, 0.00091f);
    __mac_pair(14, 112, 0.000723f);
    __mac_pair(16, 110, -0.000901f);
    __mac_pair(17, 109, -0.001417f);
    __mac_pair(18, 108, -0.00111f);
    __mac_pair(20, 106, 0.001352f);
    __mac_pair(21, 105, 0.002102f);
    __mac_pair(22, 104, 0.001631f);
    __mac_pair(24, 102, -0.001951f);
    __mac_pair(25, 101, -0.003009f);
    __mac_pair(26, 100, -0.002317f);
    __mac_pair(28, 98, 0.002736f);
    __mac_pair(29, 97, 0.004196f);
    __mac_pair(30, 96, 0.003214f);
    __mac_pair(32, 94, -0.003759f);
    __mac_pair(33, 93, -0.005743f);
    __mac_pair(34, 92, -0.004383f);
    __mac_pair(36, 90, 0.005098f);
    __mac_pair(37, 89, 0.007772f);
    __mac_pair(38, 88, 0.005923f);
    __mac_pair(40, 86, -0.00688f);
    __mac_pair(41, 85, -0.010491f);
    __mac_pair(42, 84, -0.008003f);
    __mac_pair(44, 82, 0.009337f);
    __mac_pair(45, 81, 0.014289f);
    __mac_pair(46, 80, 0.010952f);
    __mac_pair(48, 78, -0.012952f);
    __mac_pair(49, 77, -0.020005f);
    __mac_pair(50, 76, -0.015508f);
    __mac_pair(52, 74, 0.018914f);
    __mac_pair(53, 73, 0.02983f);
    __mac_pair(54, 72, 0.023729f);
    __mac_pair(56, 70, -0.03115f);
    __mac_pair(57, 69, -0.05183f);
    __mac_pair(58, 68, -0.044294f);
    __mac_pair(60, 66, 0.074591f);
    __mac_pair(61, 65, 0.158744f);
    __mac_pair(62, 64, 0.224934f);
    acc += (0.25f)*w[63];
    return acc;
  }

  static const float __not_in_flash_func(hpf_200f)(const float sample)
  {
    // 31250
    // att: 60dB
    // Lo: 200
    // symmetric: 255 taps as 127 pairs + centre tap. Each sample is
    // written twice, 255 apart, so the newest 255 samples are always
    // contiguous at x[p]..x[p+254]: no index wrap, fixed offsets.
    static float x[2*255] = { 0.0f };
    static uint32_t p = 0;
    if (p == 0)
    {
      p = 255;
    }
    p--;
    x[p] = sample;
    x[p+255] = sample;
    const float *w = &x[p];
    float acc = 0;
    __mac_pair(0, 254, 0.000047f);
    __mac_pair(1, 253, 0.000055f);
    __mac_pair(2, 252, 0.000062f);
    __mac_pair(3, 251, 0.000071f);
    __mac_pair(4, 250, 0.00008f);
    __mac_pair(5, 249, 0.00009f);
    __mac_pair(6, 248, 0.0001f);
    __mac_pair(7, 247, 0.000111f);
    __mac_pair(8, 246, 0.000122f);
    __mac_pair(9, 245, 0.000134f);
    __mac_pair(10, 244, 0.000146f);
    __mac_pair(11, 243, 0.000158f);
    __mac_pair(12, 242, 0.000171f);
    __mac_pair(13, 241, 0.000185f);
    __mac_pair(14, 240, 0.000198f);
    __mac_pair(15, 239, 0.000212f);
    __mac_pair(16, 238, 0.000226f);
    __mac_pair(17, 237, 0.00024f);
    __mac_pair(18, 236, 0.000254f);
    __mac_pair(19, 235, 0.000268f);
    __mac_pair(20, 234, 0.000282f);
    __mac_pair(21, 233, 0.000295f);
    __mac_pair(22, 232, 0.000308f);
    __mac_pair(23, 231, 0.000321f);
    __mac_pair(24, 230, 0.000333f);
    __mac_pair(25, 229, 0.000344f);
    __mac_pair(26, 228, 0.000355f);
    __mac_pair(27, 227, 0.000364f);
    __mac_pair(28, 226, 0.000373f);
    __mac_pair(29, 225, 0.00038f);
    __mac_pair(30, 224, 0.000385f);
    __mac_pair(31, 223, 0.000389f);
    __mac_pair(32, 222, 0.000392f);
    __mac_pair(33, 221, 0.000392f);
    __mac_pair(34, 220, 0.00039f);
    __mac_pair(35, 219, 0.000386f);
    __mac_pair(36, 218, 0.00038f);
    __mac_pair(37, 217, 0.000371f);
    __mac_pair(38, 216, 0.000359f);
    __mac_pair(39, 215, 0.000344f);
    __mac_pair(40, 214, 0.000326f);
    __mac_pair(41, 213, 0.000305f);
    __mac_pair(42, 212, 0.00028f);
    __mac_pair(43, 211, 0.000252f);
    __mac_pair(44, 210, 0.000219f);
    __mac_pair(45, 209, 0.000183f);
    __mac_pair(46, 208, 0.000142f);
    __mac_pair(47, 207, 0.000097f);
    __mac_pair(48, 206, 0.000047f);
    __mac_pair(49, 205, -0.000007f);
    __mac_pair(50, 204, -0.000066f);
    __mac_pair(51, 203, -0.000131f);
    __mac_pair(52, 202, -0.0002f);
    __mac_pair(53, 201, -0.000275f);
    __mac_pair(54, 200, -0.000355f);
    __mac_pair(55, 199, -0.000441f);
    __mac_pair(56, 198, -0.000533f);
    __mac_pair(57, 197, -0.00063f);
    __mac_pair(58, 196, -0.000733f);
    __mac_pair(59, 195, -0.000842f);
    __mac_pair(60, 194, -0.000957f);
    __mac_pair(61, 193, -0.001078f);
    __mac_pair(62, 192, -0.001205f);
    __mac_pair(63, 191, -0.001339f);
    __mac_pair(64, 190, -0.001478f);
    __mac_pair(65, 189, -0.001623f);
    __mac_pair(66, 188, -0.001775f);
    __mac_pair(67, 187, -0.001932f);
    __mac_pair(68, 186, -0.002095f);
    __mac_pair(69, 185, -0.002265f);
    __mac_pair(70, 184, -0.00244f);
    __mac_pair(71, 183, -0.00262f);
    __mac_pair(72, 182, -0.002806f);
    __mac_pair(73, 181, -0.002998f);
    __mac_pair(74, 180, -0.003195f);
    __mac_pair(75, 179, -0.003397f);
    __mac_pair(76, 178, -0.003604f);
    __mac_pair(77, 177, -0.003815f);
    __mac_pair(78, 176, -0.004031f);
    __mac_pair(79, 175, -0.004252f);
    __mac_pair(80, 174, -0.004476f);
    __mac_pair(81, 173, -0.004704f);
    __mac_pair(82, 172, -0.004935f);
    __mac_pair(83, 171, -0.005169f);
    __mac_pair(84, 170, -0.005406f);
    __mac_pair(85, 169, -0.005646f);
    __mac_pair(86, 168, -0.005887f);
    __mac_pair(87, 167, -0.006131f);
    __mac_pair(88, 166, -0.006376f);
    __mac_pair(89, 165, -0.006622f);
    __mac_pair(90, 164, -0.006868f);
    __mac_pair(91, 163, -0.007115f);
    __mac_pair(92, 162, -0.007361f);
    __mac_pair(93, 161, -0.007607f);
    __mac_pair(94, 160, -0.007852f);
    __mac_pair(95, 159, -0.008096f);
    __mac_pair(96, 158, -0.008338f);
    __mac_pair(97, 157, -0.008577f);
    __mac_pair(98, 156, -0.008814f);
    __mac_pair(99, 155, -0.009047f);
    __mac_pair(100, 154, -0.009278f);
    __mac_pair(101, 153, -0.009504f);
    __mac_pair(102, 152, -0.009726f);
    __mac_pair(103, 151, -0.009943f);
    __mac_pair(104, 150, -0.010154f);
    __mac_pair(105, 149, -0.010361f);
    __mac_pair(106, 148, -0.010561f);
    __mac_pair(107, 147, -0.010754f);
    __mac_pair(108, 146, -0.010941f);
    __mac_pair(109, 145, -0.011121f);
    __mac_pair(110, 144, -0.011293f);
    __mac_pair(111, 143, -0.011458f);
    __mac_pair(112, 142, -0.011614f);
    __mac_pair(113, 141, -0.011761f);
    __mac_pair(114, 140, -0.0119f);
    __mac_pair(115, 139, -0.01203f);
    __mac_pair(116, 138, -0.01215f);
    __mac_pair(117, 137, -0.012261f);
    __mac_pair(118, 136, -0.012362f);
    __mac_pair(119, 135, -0.012453f);
    __mac_pair(120, 134, -0.012534f);
    __mac_pair(121, 133, -0.012604f);
    __mac_pair(122, 132, -0.012664f);
    __mac_pair(123, 131, -0.012713f);
    __mac_pair(124, 130, -0.012751f);
    __mac_pair(125, 129, -0.012778f);
    __mac_pair(126, 128, -0.012795f);
    acc += (0.9872f)*w[127];
    return acc;
  }

  static const float __not_in_flash_func(lpf_3000f)(const float sample)
  {
    // 31250
    // LPF: 3000 Hz
    // att: 60dB
    // 127 taps
    // symmetric: 127 taps as 63 pairs + centre tap. Each sample is
    // written twice, 127 apart, so the newest 127 samples are always
    // contiguous at x[p]..x[p+126]: no index wrap, fixed offsets.
    static float x[2*127] = { 0.0f };
    static uint32_t p = 0;
    if (p == 0)
    {
      p = 127;
    }
    p--;
    x[p] = sample;
    x[p+127] = sample;
    const float *w = &x[p];
    float acc = 0;
    __mac_pair(0, 126, 0.000031f);
    __mac_pair(1, 125, -0.000039f);
    __mac_pair(2, 124, -0.000131f);
    __mac_pair(3, 123, -0.000204f);
    __mac_pair(4, 122, -0.000212f);
    __mac_pair(5, 121, -0.000123f);
    __mac_pair(6, 120, 0.000061f);
    __mac_pair(7, 119, 0.000287f);
    __mac_pair(8, 118, 0.000466f);
    __mac_pair(9, 117, 0.0005f);
    __mac_pair(10, 116, 0.000329f);
    __mac_pair(11, 115, -0.000036f);
    __mac_pair(12, 114, -0.000491f);
    __mac_pair(13, 113, -0.000866f);
    __mac_pair(14, 112, -0.00098f);
    __mac_pair(15, 111, -0.000718f);
    __mac_pair(16, 110, -0.000096f);
    __mac_pair(17, 109, 0.000714f);
    __mac_pair(18, 108, 0.00142f);
    __mac_pair(19, 107, 0.001711f);
    __mac_pair(20, 106, 0.001377f);
    __mac_pair(21, 105, 0.00042f);
    __mac_pair(22, 104, -0.000903f);
    __mac_pair(23, 103, -0.002132f);
    __mac_pair(24, 102, -0.002757f);
    __mac_pair(25, 101, -0.002412f);
    __mac_pair(26, 100, -0.001052f);
    __mac_pair(27, 99, 0.000973f);
    __mac_pair(28, 98, 0.002982f);
    __mac_pair(29, 97, 0.00418f);
    __mac_pair(30, 96, 0.003955f);
    __mac_pair(31, 95, 0.00215f);
    __mac_pair(32, 94, -0.000799f);
    __mac_pair(33, 93, -0.003931f);
    __mac_pair(34, 92, -0.006058f);
    __mac_pair(35, 91, -0.006186f);
    __mac_pair(36, 90, -0.00394f);
    __mac_pair(37, 89, 0.000195f);
    __mac_pair(38, 88, 0.004923f);
    __mac_pair(39, 87, 0.008512f);
    __mac_pair(40, 86, 0.009393f);
    __mac_pair(41, 85, 0.006788f);
    __mac_pair(42, 84, 0.001136f);
    __mac_pair(43, 83, -0.005886f);
    __mac_pair(44, 82, -0.011803f);
    __mac_pair(45, 81, -0.014153f);
    __mac_pair(46, 80, -0.011423f);
    __mac_pair(47, 79, -0.003773f);
    __mac_pair(48, 78, 0.006743f);
    __mac_pair(49, 77, 0.016616f);
    __mac_pair(50, 76, 0.021929f);
    __mac_pair(51, 75, 0.019716f);
    __mac_pair(52, 74, 0.009219f);
    __mac_pair(53, 73, -0.007418f);
    __mac_pair(54, 72, -0.025311f);
    __mac_pair(55, 71, -0.037928f);
    __mac_pair(56, 70, -0.038867f);
    __mac_pair(57, 69, -0.02382f);
    __mac_pair(58, 68, 0.007851f);
    __mac_pair(59, 67, 0.052454f);
    __mac_pair(60, 66, 0.102496f);
    __mac_pair(61, 65, 0.148319f);
    __mac_pair(62, 64, 0.180451f);
    acc += (0.192f)*w[63];
    return acc;
  }

  static const float __not_in_flash_func(jnr_maf1)(const float v)
  {
    static float element[JNR_FILTER_LENGTH] = {0.0f};
    static uint8_t p = 0;
    static float sum = 0.0f;
    sum = sum - element[p] + v;
    element[p++] = v;
    p &= (JNR_FILTER_LENGTH-1);
    return sum / ((float)JNR_FILTER_LENGTH);
  }

  static const float __not_in_flash_func(jnr_maf2)(const float v)
  {
    static float element[JNR_FILTER_LENGTH] = {0.0f};
    static uint8_t p = 0;
    static float sum = 0.0f;
    sum = sum - element[p] + v;
    element[p++] = v;
    p &= (JNR_FILTER_LENGTH-1);
    return sum / ((float)JNR_FILTER_LENGTH);
  }

  static const float __not_in_flash_func(jnr_maf3)(const float v)
  {
    static float element[JNR_FILTER_LENGTH] = {0.0f};
    static uint8_t p = 0;
    static float sum = 0.0f;
    sum = sum - element[p] + v;
    element[p++] = v;
    p &= (JNR_FILTER_LENGTH-1);
    return sum / ((float)JNR_FILTER_LENGTH);
  }

  static const float __not_in_flash_func(jnr_maf4)(const float v)
  {
    static float element[JNR_FILTER_LENGTH] = {0.0f};
    static uint8_t p = 0;
    static float sum = 0.0f;
    sum = sum - element[p] + v;
    element[p++] = v;
    p &= (JNR_FILTER_LENGTH-1);
    return sum / ((float)JNR_FILTER_LENGTH);
  }

  static const float __not_in_flash_func(jnr)(const float s,const uint32_t level)
  {
    // just noise reduction (not dynamic)
    switch (level)
    {
      case 1: return jnr_maf1(s);
      case 2: return jnr_maf2(FILTER::jnr_maf1(s));
      case 3: return jnr_maf4(FILTER::jnr_maf3(FILTER::jnr_maf2(FILTER::jnr_maf1(s))));
    }
    return s;
  }

  static const float __not_in_flash_func(ma1)(const float v)
  {
    static int32_t element[ADC_FILTER_LENGTH] = {0};
    static uint8_t p = 0;
    static int32_t sum = 0.0f;
    sum = sum - element[p] + v;
    element[p++] = v;
    p &= (ADC_FILTER_LENGTH-1);
    return sum / ADC_FILTER_LENGTH;
  }

  static const float __not_in_flash_func(ma2)(const float v)
  {
    static int32_t element[ADC_FILTER_LENGTH] = {0};
    static uint8_t p = 0;
    static int32_t sum = 0.0f;
    sum = sum - element[p] + v;
    element[p++] = v;
    p &= (ADC_FILTER_LENGTH-1);
    return sum / ADC_FILTER_LENGTH;
  }

  typedef const float (*bw_func_t)(const float);
  static const bw_func_t bwf[5] =
  {
    lpf_2200f_rx, // BW: 2000Hz
    lpf_2400f_rx, // BW: 2200Hz
    lpf_2600f_rx, // BW: 2400Hz
    lpf_2800f_rx, // BW: 2600Hz
    lpf_3000f_rx  // BW: 2800Hz
  };
}

#endif