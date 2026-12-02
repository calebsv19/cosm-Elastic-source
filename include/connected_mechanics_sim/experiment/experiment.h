#ifndef CMS_EXPERIMENT_H
#define CMS_EXPERIMENT_H
#include "connected_mechanics_sim/project/project_types.h"
#define CMS_EXPERIMENT_FIELDS 16u
#include "connected_mechanics_sim/session/session_types.h"
typedef struct CmsExperimentUi {
    bool visible,draft,comparison;int focused;bool replace_text;
    ConnectedMechanicsProjectDocument candidate;
    ConnectedMechanicsSessionIdentity base;
    char input[96],message[160];
} CmsExperimentUi;
typedef struct CmsPhysicalField {const char *name,*unit;double value,minimum,maximum;} CmsPhysicalField;
size_t cms_experiment_fields(const ConnectedMechanicsProjectDocument *,CmsPhysicalField *);
bool cms_experiment_set(ConnectedMechanicsProjectDocument *,size_t,double);
bool cms_experiment_example(size_t,ConnectedMechanicsProjectDocument *);
#endif
