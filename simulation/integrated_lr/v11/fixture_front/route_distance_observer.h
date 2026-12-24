#ifndef ROUTE_DISTANCE_OBSERVER_H
#define ROUTE_DISTANCE_OBSERVER_H
#include <stdbool.h>
#include <math.h>

/* Experimental 20 mm stripe / 24 mm sensor spacing, 3.5 mm Gaussian with
 * 0.2 surround. Tabulated normalized reflection for absolute distance from
 * stripe center (1 mm intervals, clipped like firmware normalization).
 * It is a provisional optical model, NOT a measured calibration curve. */
typedef struct {
    float center_mm, lower_mm, upper_mm, residual;
    bool valid, near_edge;
} route_distance_observation_t;

static inline float route_model_reflection(unsigned distance_mm)
{
    static const float lut[] = {
        0,0,0,0,0,4.96f,11.39f,17.81f,24.24f,37.02f,
        49.81f,62.59f,75.37f,81.66f,87.95f,94.23f
    };
    return distance_mm < sizeof(lut)/sizeof(lut[0]) ? lut[distance_mm] : 100.0f;
}
static inline unsigned route_distance_abs(int x) { return (unsigned)(x<0?-x:x); }
/* Coordinate is positive to the right (D). Search *both* sides; active
 * boundary only defines the target, never eliminates conflicting evidence.
 * With B/D = 100/0, for example, the stripe may lie anywhere in a plateau;
 * return the possible interval rather than inventing a signed displacement. */
static inline route_distance_observation_t route_distance_observe(float b,float d,bool right_boundary)
{
    route_distance_observation_t o={0};
    if(!isfinite(b)||!isfinite(d)||b<0||b>100||d<0||d>100||
       fabsf(b-d)<25.0f) return o;
    float costs[69],best=1e9f;
    int best_x=0;
    for(int x=-34;x<=34;++x){
        float e_b=b-route_model_reflection(route_distance_abs(x+12));
        float e_d=d-route_model_reflection(route_distance_abs(x-12));
        float e=(e_b*e_b+e_d*e_d)*0.5f;
        costs[x+34]=e;
        if(e<best){best=e;best_x=x;}
    }
    if(best>64.0f)return o;
    int lo=34,hi=-34;
    for(int x=-34;x<=34;++x) if(costs[x+34]<=best+25.0f){
        if(x<lo)lo=x;
        if(x>hi)hi=x;
    }
    float target=right_boundary?-12.0f:12.0f;
    o.center_mm=(float)best_x;
    o.lower_mm=(float)lo;o.upper_mm=(float)hi;o.residual=sqrtf(best);
    /* Reject ambiguous estimates or wrong-side observations. The bounded
     * interval may still certify that the robot is near the desired edge. */
    o.valid=hi-lo<=6 && ((target>0&&lo>0)||(target<0&&hi<0));
    o.near_edge=lo>=target-8 && hi<=target+8;
    if(o.valid)o.center_mm=(lo+hi)*0.5f;
    return o;
}
#endif
