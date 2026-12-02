#include "connected_mechanics_sim/mechanics/mechanics_contact_material.h"
#include <math.h>
static bool valid(ConnectedMechanicsContactCoefficients c) {
    return isfinite(c.friction) && c.friction >= 0 && c.friction <= 10 &&
        isfinite(c.restitution) && c.restitution >= 0 && c.restitution <= 1;
}
static bool same(uint64_t a,uint64_t b,uint64_t c,uint64_t d) {
    return (a==c && b==d) || (a==d && b==c);
}
bool connected_mechanics_sim_contact_material_resolve(
    uint32_t version,uint64_t a,uint64_t b,
    const ConnectedMechanicsContactPair *pairs,size_t count,
    ConnectedMechanicsContactCoefficients fallback,
    ConnectedMechanicsContactMaterialSource source,uint32_t policy,
    ConnectedMechanicsResolvedContactMaterial *out) {
    if(!out || version!=1 || count>CONNECTED_MECHANICS_CONTACT_PAIR_CAPACITY ||
       (count && !pairs) || policy>1 || !valid(fallback) ||
       (source!=CONNECTED_MECHANICS_CONTACT_COLLIDER_FALLBACK &&
        source!=CONNECTED_MECHANICS_CONTACT_SCENE_FALLBACK))return false;
    ConnectedMechanicsResolvedContactMaterial result={0};
    result.version=version;result.surface_low=a<b?a:b;result.surface_high=a<b?b:a;
    result.coefficients=fallback;result.source=source;
    for(size_t i=0;i<count;++i) {
        const ConnectedMechanicsContactPair *p=&pairs[i];
        if(!p->surface_a || !p->surface_b || !valid(p->coefficients))return false;
        for(size_t j=0;j<i;++j)
            if(same(p->surface_a,p->surface_b,pairs[j].surface_a,pairs[j].surface_b))return false;
        if(same(a,b,p->surface_a,p->surface_b)) {
            result.coefficients=p->coefficients;
            result.source=CONNECTED_MECHANICS_CONTACT_PAIR_OVERRIDE;
        }
    }
    if(!policy)result.coefficients.friction=0;
    *out=result;return true;
}
