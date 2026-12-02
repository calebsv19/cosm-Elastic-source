#ifndef CMS_SURFACE_H
#define CMS_SURFACE_H
#include "connected_mechanics_sim/session/session.h"
#include "core_mesh_asset.h"
/* Accepted-copy policy. Neither preflight nor capture advances the owner. */
bool cms_surface_preflight(const ConnectedMechanicsAppContext *,char *,size_t);
bool cms_surface_write(const ConnectedMechanicsAppContext *,const char *,char *,size_t);
bool cms_c3_surface_preflight(const ConnectedMechanicsAppContext *,char *,size_t);
bool cms_c3_surface_write(const ConnectedMechanicsAppContext *,const char *,char *,size_t);
void cms_surface_sha256(const void *,size_t,char [65]);
char *cms_surface_manifest(const ConnectedMechanicsAppContext *,const char *,const char *,const char *,const char *);
#endif
