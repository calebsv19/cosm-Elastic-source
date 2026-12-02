#include "connected_mechanics_sim/mechanics/mechanics_coulomb_response.h"
#include <math.h>
#include <string.h>
bool connected_mechanics_sim_coulomb_response(double knn,double ktt,double knt,
    double vn,double vt,double friction,ConnectedMechanicsCoulombResponse *out) {
    if(!out||!isfinite(knn)||knn<0||!isfinite(ktt)||ktt<0||!isfinite(knt)||
       !isfinite(vn)||!isfinite(vt)||!isfinite(friction)||friction<0)return false;
    ConnectedMechanicsCoulombResponse result;memset(&result,0,sizeof(result));
    if(vn>=0||knn==0){*out=result;return true;}
    double jn=-vn/knn,jt=0;
    if(friction>0){
        double ratio=knt/knn,schur=ktt-knt*ratio;
        if(!isfinite(schur)||schur<=0)return false;
        jt=(-vt+ratio*vn)/schur;jn=(-vn-knt*jt)/knn;
        if(jn<0||fabs(jt)>friction*jn){
            double free_slip=vt-knt*vn/knn;
            double direction=free_slip>0?-1:1;
            double denominator=knn+direction*friction*knt;
            if(!isfinite(denominator)||denominator<=0)return false;
            jn=-vn/denominator;jt=direction*friction*jn;result.sliding=true;
        }
    }
    if(!isfinite(jn)||jn<0||!isfinite(jt))return false;
    result.normal_impulse=jn;result.tangent_impulse=jt;result.applied=jn>0;
    *out=result;return true;
}
