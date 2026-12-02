#ifndef CMS_REVIEW3D_H
#define CMS_REVIEW3D_H
#include "review.h"
CmsReviewRun *cms_review3d_decode_run(const struct cJSON *);
void cms_review3d_examples(struct ConnectedMechanicsAppContext *);
bool cms_review3d_open(struct ConnectedMechanicsAppContext *,const char *);
void cms_review3d_select(struct ConnectedMechanicsAppContext *,size_t);
void cms_review3d_compare(struct ConnectedMechanicsAppContext *);
void cms_review3d_fit(struct ConnectedMechanicsAppContext *);
void cms_review3d_copy(struct ConnectedMechanicsAppContext *,CmsReviewFrame *);
int cms_review3d_event(struct ConnectedMechanicsAppContext *,const SDL_Event *);
CoreViewport3DVec3d cms_review3d_transform(const double[3]);
CoreResult cms_review3d_render(struct ConnectedMechanicsRenderPipelineState *,KitRenderFrame *);
CoreResult cms_review3d_geometry(KitRenderFrame *,const CmsReview3dSample *,KitRenderRect,const CoreViewport3DState *,KitRenderColor);
CoreResult cms_review3d_geometry_triangle(KitRenderFrame *,const CmsReview3dSample *,KitRenderRect,const CoreViewport3DState *,KitRenderColor,const unsigned [3]);
#endif
