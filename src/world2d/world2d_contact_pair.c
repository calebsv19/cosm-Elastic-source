#include "world2d_contact_pair.h"
#include <float.h>
#include <math.h>
#include <stddef.h>
bool cms_w2_contact_pair(double a,double b,double c,double q0,double q1,double out[2])
{
    if(out==NULL||!isfinite(a)||!isfinite(b)||!isfinite(c)||!isfinite(q0)||!isfinite(q1)||a<=0||c<=0)return false;
    double sa=sqrt(a),sc=sqrt(c),rho=(b/sa)/sc,det=fma(-rho,rho,1);
    if(!isfinite(rho)||det<=64*DBL_EPSILON)return false;
    double x=0,y=0;
    if(q0>=0&&q1>=0){}
    else if(q0<0&&q1+b*(-q0/a)>=0)x=-q0/a;
    else if(q1<0&&q0+b*(-q1/c)>=0)y=-q1/c;
    else {
        double u=q0/sa,v=q1/sc;
        x=(rho*v-u)/(det*sa);y=(rho*u-v)/(det*sc);
        if(x<0||y<0)return false;
    }
    if(!isfinite(x)||!isfinite(y))return false;
    out[0]=x;out[1]=y;return true;
}
