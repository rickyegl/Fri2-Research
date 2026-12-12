// Linux, double precision MuJoCo 3.3.7 only. Record the same solved state as sim.trial.
#include <mujoco/mujoco.h>
#include <string.h>
#include <stdint.h>

_Static_assert(sizeof(mjtNum)==8, "double precision required");

int record_rollout(const mjModel* m, mjData* d, int steps, const double* ctrl,
                   const uint8_t* lookup, const int* body, int* collision, double* trace) {
  if (mj_version()!=337 || mjVERSION_HEADER!=337 || m->nq!=30 || m->nv!=28 ||
      m->nu!=16 || m->nbody!=23) return 1;
  for (int j=0; j<2; ++j) if (body[j]<1 || body[j]>=m->nbody) return 2;
  for (int i=0; i<steps; ++i) {
    memcpy(d->ctrl, ctrl + i*16, 16*sizeof(double));
    mj_step(m,d);
    int flags[2]={0,0};
    for (int c=0; c<d->ncon; ++c) {
      const int a=d->contact[c].geom[0], b=d->contact[c].geom[1];
      if (a<0 || b<0 || a>=m->ngeom || b>=m->ngeom) return 3;
      for (int j=0; j<2; ++j) {
        const int mask=lookup[(a*m->ngeom + b)*2+j];
        flags[j]|=mask;
        if (mask==8 && collision[2*j]<0) {
          collision[2*j]=a;
          collision[2*j+1]=b;
        }
      }
    }
    // Each row has position, tilt cosine, contact mask, item velocity, arm q and arm v.
    for (int j=0; j<2; ++j) {
      double* t=trace+(i*2+j)*25;
      memcpy(t,d->xpos+3*body[j],3*sizeof(double));
      t[3]=d->xmat[9*body[j]+8];
      t[4]=flags[j];
      memcpy(t+5,d->qvel+16+j*6,6*sizeof(double));
      memcpy(t+11,d->qpos+j*8,8*sizeof(double));
      memcpy(t+19,d->qvel+j*8,6*sizeof(double));
    }
  }
  return 0;
}
