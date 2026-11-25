/**
 * @file friction_map.c
 * @brief See friction_map.h.
 */
#include "motor/friction_map.h"
#include "math/ag_math.h"

void FrictionMap_Clear(friction_map_t *fm)
{
    fm->valid    = false;
    fm->learning = false;
    fm->learned  = 0u;
    fm->acc_bin  = -1;
    fm->acc_sum  = 0.0f;
    fm->acc_n    = 0u;
    fm->first    = -1;
    fm->last     = -1;
}

void FrictionMap_LearnStart(friction_map_t *fm, float origin_rad, float dir, float travel_rad)
{
    FrictionMap_Clear(fm);
    for (uint32_t k = 0u; k < AG_FRICTION_MAP_BINS; k++)
    {
        fm->base_mrad[k] = FRICTION_MAP_EMPTY;
    }
    fm->origin_rad = origin_rad;
    fm->dir        = (dir >= 0.0f) ? 1.0f : -1.0f;
    fm->bin_rad    = AG_Max(travel_rad, 1.0e-3f) / (float) AG_FRICTION_MAP_BINS;
    fm->learning   = true;
}

static void FrictionMap_CloseBin(friction_map_t *fm)
{
    if ((fm->acc_bin >= 0) && (fm->acc_bin < (int32_t) AG_FRICTION_MAP_BINS) && (fm->acc_n > 0u))
    {
        float mean_mrad = 1000.0f * fm->acc_sum / (float) fm->acc_n;
        if (fm->base_mrad[fm->acc_bin] == FRICTION_MAP_EMPTY)
        {
            fm->learned++;
        }
        fm->base_mrad[fm->acc_bin] = (int16_t) AG_Clamp(mean_mrad, -32000.0f, 32000.0f);
        if ((fm->first < 0) || (fm->acc_bin < fm->first)) { fm->first = fm->acc_bin; }
        if (fm->acc_bin > fm->last)                        { fm->last  = fm->acc_bin; }
    }
    fm->acc_sum = 0.0f;
    fm->acc_n   = 0u;
}

void FrictionMap_LearnSample(friction_map_t *fm, float pos_rad, float delta_rad)
{
    if (!fm->learning)
    {
        return;
    }
    float x = fm->dir * (pos_rad - fm->origin_rad) / fm->bin_rad;
    if ((x < 0.0f) || (x >= (float) AG_FRICTION_MAP_BINS))
    {
        return;
    }
    int32_t bin = (int32_t) x;
    if (bin != fm->acc_bin)
    {
        FrictionMap_CloseBin(fm);
        fm->acc_bin = bin;
    }
    fm->acc_sum += delta_rad;
    if (fm->acc_n < 0xFFFFu)
    {
        fm->acc_n++;
    }
}

void FrictionMap_LearnAbort(friction_map_t *fm)
{
    FrictionMap_Clear(fm);
}

bool FrictionMap_LearnFinish(friction_map_t *fm, uint16_t min_bins)
{
    if (!fm->learning)
    {
        return fm->valid;
    }
    fm->learning = false;               /* the fast loop stops writing before the table is touched here */
    FrictionMap_CloseBin(fm);
    fm->acc_bin = -1;
    if ((fm->learned < min_bins) || (fm->first < 0))
    {
        FrictionMap_Clear(fm);
        return false;
    }
    /* Bins the move skipped (estimate not usable for a moment) take the line between their neighbours. */
    int32_t prev = fm->first;
    for (int32_t k = fm->first + 1; k <= fm->last; k++)
    {
        if (fm->base_mrad[k] == FRICTION_MAP_EMPTY)
        {
            continue;
        }
        if (k > prev + 1)
        {
            float a = (float) fm->base_mrad[prev];
            float b = (float) fm->base_mrad[k];
            for (int32_t j = prev + 1; j < k; j++)
            {
                float f = (float) (j - prev) / (float) (k - prev);
                fm->base_mrad[j] = (int16_t) (a + f * (b - a));
                fm->learned++;
            }
        }
        prev = k;
    }
    fm->valid = true;
    return true;
}

bool FrictionMap_Lookup(const friction_map_t *fm, float pos_rad, float *base_rad)
{
    if (!fm->valid)
    {
        return false;
    }
    /* Bin k holds the average over [k, k+1) bin widths: its value belongs to the middle of the bin. */
    float x = fm->dir * (pos_rad - fm->origin_rad) / fm->bin_rad - 0.5f;
    if ((x < (float) fm->first - 0.5f) || (x > (float) fm->last + 0.5f))
    {
        return false;
    }
    int32_t k = (int32_t) x;
    if (x < 0.0f) { k = -1; }           /* (int32_t) truncates toward zero */
    float   f = x - (float) k;
    int32_t k0 = (k < fm->first) ? fm->first : k;
    int32_t k1 = (k + 1 > fm->last) ? fm->last : k + 1;
    if (k0 > fm->last) { k0 = fm->last; }
    float a = (float) fm->base_mrad[k0];
    float b = (float) fm->base_mrad[k1];
    *base_rad = 0.001f * (a + f * (b - a));
    return true;
}
