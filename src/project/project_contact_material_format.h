#ifndef CMS_PROJECT_CONTACT_MATERIAL_FORMAT_H
#define CMS_PROJECT_CONTACT_MATERIAL_FORMAT_H
#include "connected_mechanics_sim/mechanics/mechanics_contact_binding.h"
#define CMS_CONTACT_MATERIAL_TEXT_CAPACITY 16384u
bool cms_project_contact_material_serialize(const ConnectedMechanicsContactBindings *b,char *out,size_t capacity);
bool cms_project_contact_material_parse(const char *text,ConnectedMechanicsContactBindings *out);
bool cms_project_surface_ids_serialize(const uint64_t *ids,size_t count,char *out,size_t capacity);
bool cms_project_surface_ids_parse(char *text,uint64_t *ids,size_t count);
#endif
