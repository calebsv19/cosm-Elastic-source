#ifndef CMS_REVIEW_TYPES_H
#define CMS_REVIEW_TYPES_H
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "kit_ui.h"
#include "review3d_types.h"
#include "kit_ui_surface.h"
#define CMS_REVIEW_RUNS 4u
#define CMS_REVIEW_SAMPLES 4096u
typedef struct CmsReviewSample {uint64_t tick;double disc[3],cloth[10],energy,impulse;double disc_velocity[2],edge_velocity[2],endpoint_velocities[4],normal_impulse[2];double weights[2],endpoint_impulses[4],witness[2],normal[2],gap,work;uint64_t contacts;} CmsReviewSample;
typedef struct CmsReviewRun {
    char id[129],request_sha[65],seal_sha[65],reason[40],notice[160];
    uint64_t domain,rate,end_tick,accepted_tick,begin_tick;bool complete,contact,edge,failed,oblique,centre;
    double height,speed,young,offset,horizontal_speed;size_t count;CmsReviewSample *samples;
    bool three_d;char label[25];CmsReview3dSample *samples3d;
} CmsReviewRun;
typedef struct CmsReviewState {
    CmsReviewRun *runs[CMS_REVIEW_RUNS];size_t count,index;
    CmsReviewRun *library[CMS_REVIEW3D_RUNS];size_t library_count,selected;
    unsigned launch_run;bool launch_compare,comparing,orbit_drag,pan_drag;CoreViewport3DState camera3d;
    char catalog3d[1024];unsigned launch_index;double elapsed;
    bool active,playing,scrubbing,space_held;float width,height;uint32_t epoch;KitUiSurface surface;
    char outcomes[4][128];size_t outcome_count;
    char set_path[1024],message[192],worker[1024],bundle[1024],request[1024],compare[1024],compare_request[1024];
} CmsReviewState;
typedef struct CmsReviewFrame {
    bool active,paused;size_t count,index,total;uint64_t rate,tick;
    CmsReviewRun info[CMS_REVIEW_RUNS];CmsReviewSample sample[CMS_REVIEW_RUNS];
    CmsReview3dSample sample3d[CMS_REVIEW_RUNS];bool sample_available[CMS_REVIEW_RUNS];
    size_t library_count,selected;bool comparing;char library_labels[CMS_REVIEW3D_RUNS][25];CoreViewport3DState camera3d;
    char outcomes[4][128];size_t outcome_count;
    char message[192];KitUiSurfaceKey hovered,pressed,focused;
} CmsReviewFrame;
#endif
