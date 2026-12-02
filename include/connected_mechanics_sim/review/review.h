#ifndef CMS_REVIEW_H
#define CMS_REVIEW_H
#include "review_types.h"
#include <SDL2/SDL.h>
struct ConnectedMechanicsAppContext;
char *cms_review_verified(const char *,const char *,const char *,int,char *,size_t);
void cms_review_run_free(CmsReviewRun *);
struct cJSON;
bool cms_review_oblique_header(const struct cJSON *,CmsReviewRun *);
bool cms_review_oblique_sample(const struct cJSON *,CmsReviewSample *);
struct ConnectedMechanicsRenderPipelineState;
CoreResult cms_review_oblique_details(struct ConnectedMechanicsRenderPipelineState *,KitRenderFrame *,const CmsReviewRun *,const CmsReviewSample *,float,float *,float,bool);
CoreResult cms_review_oblique_witness(KitRenderFrame *,const CmsReviewSample *,float,float,float);
bool cms_review_edge_header(const struct cJSON *,CmsReviewRun *);
bool cms_review_edge_sample(const struct cJSON *,CmsReviewSample *,bool);
CoreResult cms_review_centre_render(KitRenderFrame *,const CmsReviewSample *,float,float,float,KitRenderColor,bool);
CoreResult cms_review_edge_render(KitRenderFrame *,const CmsReviewSample *,float,float,float,KitRenderColor,bool);
const char *cms_review_status(const CmsReviewRun *);
CmsReviewRun *cms_review_decode(const char *,char *,size_t);
bool cms_review_open(struct ConnectedMechanicsAppContext *,const char *,const char *,bool);
bool cms_review_open_set(struct ConnectedMechanicsAppContext *,const char *);
void cms_review_close(struct ConnectedMechanicsAppContext *);
void cms_review_step(struct ConnectedMechanicsAppContext *,int);
void cms_review_seek(struct ConnectedMechanicsAppContext *,size_t);
void cms_review_advance(struct ConnectedMechanicsAppContext *,double);
void cms_review_copy(struct ConnectedMechanicsAppContext *,CmsReviewFrame *);
void cms_review_dialog(struct ConnectedMechanicsAppContext *,bool);
int cms_review_event(struct ConnectedMechanicsAppContext *,const SDL_Event *);
KitRenderRect cms_review_button(size_t,float,float);
KitRenderRect cms_review_timeline(float,float);
int cms_review_choose(int,char *,size_t);
#endif
