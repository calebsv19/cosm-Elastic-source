#ifndef CMS_WORLD2D_CONTACT_PAIR_H
#define CMS_WORLD2D_CONTACT_PAIR_H
#include <stdbool.h>
/* Solve G*lambda+q >= 0, lambda >= 0, complementarity for symmetric positive
 * definite two-row normal metric. Invalid/rank-deficient input preserves out.
 * No diagonal regularization or physical acceptance tolerance is introduced. */
bool cms_w2_contact_pair(double a,double b,double c,double q0,double q1,double out[2]);
#endif
