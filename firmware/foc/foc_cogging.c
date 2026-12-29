#include "foc_cogging.h"

#include <math.h>
#include <stddef.h>
#include <stdint.h>

#if defined(__ARMCC_VERSION)
#define FOC_COGGING_SLOW_FUNC __attribute__((noinline, section(".text.foc_slow")))
#else
#define FOC_COGGING_SLOW_FUNC
#endif

#if !defined(HOST_TEST) || !defined(FOC_TEST_EXTERNAL_TABLE)
const FocCoggingTable_t g_foc_cogging_table = {
    .iq_0p1ma = {
        -71, -81, -92, -20, 182, 465, 708, 798, 713, 517, 285, 44, -211, -458, -626, -646,
        -532, -378, -284, -264, -242, -124, 118, 423, 689, 832, 822, 674, 441, 181, -66, -305,
        -570, -861, -1103, -1171, -985, -596, -166, 146, 285, 303, 278, 239, 173, 93, 69, 170,
        384, 608, 723, 684, 538, 364, 200, 37, -139, -319, -482, -617, -732, -825, -865, -811,
        -635, -335, 68, 528, 960, 1237, 1254, 1006, 614, 242, -21, -218, -451, -742, -981, -1003,
        -742, -296, 142, 424, 528, 529, 504, 478, 433, 356, 256, 149, 38, -91, -256, -454,
        -652, -791, -812, -692, -484, -296, -222, -274, -371, -408, -341, -205, -50, 126, 372, 701,
        1031, 1219, 1174, 932, 614, 329, 93, -138, -389, -617, -746, -734, -605, -427, -268, -171,
        -142, -148, -115, 31, 306, 626, 847, 866, 695, 436, 183, -42, -272, -512, -695, -737,
        -628, -448, -308, -246, -198, -71, 174, 482, 747, 880, 852, 693, 456, 193, -74, -353,
        -656, -955, -1164, -1171, -928, -506, -66, 241, 362, 348, 277, 190, 95, 11, -4, 104,
        325, 576, 750, 790, 712, 568, 398, 215, 13, -208, -435, -648, -820, -922, -930, -838,
        -652, -367, 30, 519, 1004, 1328, 1366, 1122, 740, 389, 134, -94, -391, -745, -1012, -1030,
        -760, -324, 97, 382, 523, 571, 564, 511, 413, 293, 183, 94, 15, -75, -190, -332,
        -493, -640, -712, -657, -488, -299, -208, -261, -391, -481, -461, -352, -207, -30, 227, 586,
        966, 1215, 1228, 1031, 750, 493, 275, 40, -240, -517, -698, -726, -616, -434, -253, -124,
    },
    .cal_zero_offset_counts = 617,
    .coulomb_a = 1.311407518e-01f,
    .valid = 1U
};
#endif
_Static_assert(sizeof(g_foc_cogging_table.iq_0p1ma) == 512U, "Unexpected cogging data size");

FOC_COGGING_SLOW_FUNC float FOC_Cogging_Lookup(const FocCoggingTable_t *table, uint16_t mech_counts)
{
    if ((table == NULL) || (table->valid == 0U) || (mech_counts >= 4096U))
    {
        return 0.0f;
    }
    const uint32_t shifted = ((uint32_t)mech_counts - 8U) & 0x0FFFU;
    const uint32_t idx = shifted >> 4U;
    const uint32_t next = (idx + 1U) & 0xFFU;
    const float frac = (float)(shifted & 0x0FU) / 16.0f;
    const float y0 = table->iq_0p1ma[idx];
    const float y1 = (float)table->iq_0p1ma[next];
    return (y0 + (frac * (y1 - y0))) * FOC_COGGING_UNIT_A;
}

FOC_COGGING_SLOW_FUNC bool FOC_Cogging_CanEnable(const FocCoggingTable_t *table, int32_t zero_offset_counts)
{
    if (table == NULL)
    {
        return false;
    }

    return (table->valid != 0U) && (table->cal_zero_offset_counts == zero_offset_counts);
}

FOC_COGGING_SLOW_FUNC float FOC_Friction_Step(float speed_ramp_rad_s, float coulomb_a)
{
    if (!isfinite(speed_ramp_rad_s) || !isfinite(coulomb_a) || (coulomb_a < 0.0f))
    {
        return 0.0f;
    }

    const float amp = fminf(coulomb_a, FOC_FRICTION_LIMIT_A);
    if (speed_ramp_rad_s >= FOC_FRICTION_RAMP_RAD_S)
    {
        return amp;
    }
    if (speed_ramp_rad_s <= -FOC_FRICTION_RAMP_RAD_S)
    {
        return -amp;
    }
    return amp * (speed_ramp_rad_s / FOC_FRICTION_RAMP_RAD_S);
}

FOC_COGGING_SLOW_FUNC float FOC_Cogging_Step(const FocCoggingTable_t *table, int32_t zero_offset_counts,
                                             uint16_t mech_counts, float speed_ramp_rad_s)
{
    if (!FOC_Cogging_CanEnable(table, zero_offset_counts) || (mech_counts >= 4096U) ||
        !isfinite(speed_ramp_rad_s) || !isfinite(table->coulomb_a) || (table->coulomb_a < 0.0f))
    {
        return 0.0f;
    }
    const float iq_ff = FOC_Cogging_Lookup(table, mech_counts) +
                        FOC_Friction_Step(speed_ramp_rad_s, table->coulomb_a);
    if (!isfinite(iq_ff))
    {
        return 0.0f;
    }
    return fminf(FOC_FEEDFORWARD_LIMIT_A, fmaxf(-FOC_FEEDFORWARD_LIMIT_A, iq_ff));
}
