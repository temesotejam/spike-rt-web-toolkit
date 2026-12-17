"""Time-extended local line-relative observer trials on temporary firmware copies.
The instantaneous distance observer and bounded speed gate are kept unchanged.
Only an ambiguous instantaneous position may receive bounded temporal feedback.
"""
import test_distance_control as base
BASE_PATCH=base.patched
TEMP={
 'temporal025':(.25,False,False),
 'temporal050':(.5,False,False),
 'temporal_ensemble025':(.25,True,False),
 'temporal_ensemble050':(.5,True,False),
 'temporal_heading025':(.25,False,True),
}
for k in TEMP:base.CONFIGS[k]=(.5,40,1)
def patched(src,config):
    src=BASE_PATCH(src,config)
    if config not in TEMP:return src
    mix,ensemble,heading=TEMP[config]
    src=base.change(src,'#include "route_distance_observer.h"','#include "route_distance_observer.h"\n#include "route_temporal_observer.h"\n#include "route_distance_observer_ensemble.h"')
    src=base.change(src,'    unsigned dist_near_ticks=0;','''    unsigned temporal_tracking=0,temporal_valid=0,temporal_borrowed=0,temporal_restart=0,temporal_gyro=0,temporal_heading=0;
    route_temporal_t temporal_state={0};
    unsigned dist_near_ticks=0;''')
    src=base.change(src,'        if(dist_gate){','''        if(!dist_gate)route_temporal_reset(&temporal_state);
        if(dist_gate){''')
    src=base.change(src,'            if(spatial.near_edge)++dist_near;',f'''            if(spatial.near_edge)++dist_near;
            route_distance_observation_t history_obs={'route_distance_observe_ensemble(normalized_left,normalized_right,active_right_boundary)' if ensemble else 'spatial'};
            float history_yaw=odometry.heading_rad*ODOM_RAD_TO_DEG;
#if ROUTE_IMU_HEADING
            history_yaw=route_heading.yaw_deg;
            if(route_heading.gyro_used)++temporal_gyro;
#endif
            route_temporal_result_t temporal=route_temporal_update(&temporal_state,
                true,history_obs,active_right_boundary,odometry.distance_mm,history_yaw,dt);
            if(temporal.tracking)++temporal_tracking;
            if(temporal.valid)++temporal_valid;
            if(temporal.restarted)++temporal_restart;
            if(!spatial.valid && temporal.valid && {mix:.3f}f>0.0f){{
                float target=active_right_boundary?-12.0f:12.0f;
                float temporal_error=4.0f*(temporal.center-target)*LINE_STEERING_POLARITY;
                error+={mix:.3f}f*clamp_float(temporal_error-error,-16.0f,16.0f);
                ++temporal_borrowed;
                if(matched)last_reliable_error=error;
            }}
            /* Heading feedback only if the full feasible angular interval is
             * narrow and the offset also remains bounded; do not assume a
             * known line orientation. Experimental sign: positive leftward
             * heading needs positive (rightward) steering correction. */
            if({int(heading)} && temporal.valid && temporal.heading_hi-temporal.heading_lo<5.0f){{
                float heading_mid=(temporal.heading_lo+temporal.heading_hi)*.5f;
                error+=clamp_float(heading_mid*.4f,-4.0f,4.0f)*LINE_STEERING_POLARITY;
                ++temporal_heading;
            }}''')
    src=base.change(src,'    syslog(LOG_NOTICE,"DIST observer eligible=%u valid=%u near=%u applied=%u boost=%u",','''    syslog(LOG_NOTICE,"TEMP observer tracking=%u valid=%u borrowed=%u restart=%u gyro=%u heading=%u",
        temporal_tracking,temporal_valid,temporal_borrowed,temporal_restart,temporal_gyro,temporal_heading);
    syslog(LOG_NOTICE,"DIST observer eligible=%u valid=%u near=%u applied=%u boost=%u",''')
    return src
base.patched=patched
if __name__=='__main__':base.main()
