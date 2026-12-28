#include "spu_runtime.h"

#define SPU_BODIES(X) \
  X(0x818, spu_run_sre_a) \
  X(0x848, spu_run_sre_b) \
  X(0xa00, spu_run_ss) \
  X(0xa00, spu_run_jc) \
  X(0xa00, spu_run_p3) \
  X(0x3050, spu_task_a) \
  X(0x3050, spu_auto_d3a180) \
  X(0x3050, spu_auto_d42600) \
  X(0x818, spu_auto_1e020380) \
  X(0x848, spu_auto_1e020c00) \
  X(0xa00, spu_run_jq) \
  X(0x4c00, spu_job_pac1) \
  X(0x8000, spu_run_jq_8000)

#define SPU_JOBS(X) \
  X(spu_job_beff00, 0xbeff00u, 0) \
  X(spu_job_bfa000, 0xbfa000u, 0) \
  X(spu_job_c05d00, 0xc05d00u, 0) \
  X(spu_job_c06a80, 0xc06a80u, 0) \
  X(spu_job_c14a80, 0xc14a80u, 0) \
  X(spu_job_c17780, 0xc17780u, 0) \
  X(spu_job_c1b200, 0xc1b200u, 0) \
  X(spu_job_c1eb80, 0xc1eb80u, 0) \
  X(spu_job_c27800, 0xc27800u, 0) \
  X(spu_job_c2aa00, 0xc2aa00u, 0) \
  X(spu_job_c2cf80, 0xc2cf80u, 0) \
  X(spu_job_c3f400, 0xc3f400u, 0) \
  X(spu_job_c41a00, 0xc41a00u, 0) \
  X(spu_job_c43c00, 0xc43c00u, 0) \
  X(spu_job_c46680, 0xc46680u, 0) \
  X(spu_job_c47380, 0xc47380u, 0) \
  X(spu_job_c61380, 0xc61380u, 0) \
  X(spu_job_c62580, 0xc62580u, 0x2200) \
  X(spu_job_c8cb80, 0xc8cb80u, 0) \
  X(spu_job_c91780, 0xc91780u, 0) \
  X(spu_job_ca3480, 0xca3480u, 0) \
  X(spu_job_cb0f00, 0xcb0f00u, 0) \
  X(spu_job_cfcf80, 0xcfcf80u, 0) \
  X(spu_job_d08180, 0xd08180u, 0) \
  X(spu_job_d0da00, 0xd0da00u, 0) \
  X(spu_job_d1cd00, 0xd1cd00u, 0)

#define DECLARE(name) \
  extern void name(SPUContext*); \
  extern const uint32_t name##_range[2]; \
  extern const uint32_t name##_sigat; \
  extern const uint8_t name##_sig[16];
#define DECLARE_BODY(entry, name) DECLARE(name)
#define DECLARE_JOB(name, ea, code_end) DECLARE(name)
SPU_BODIES(DECLARE_BODY)
SPU_JOBS(DECLARE_JOB)

#define BODY_ROW(entry, name) {entry, name, name##_range, &name##_sigat, name##_sig},
const SpuBody g_spu_bodies[] = { SPU_BODIES(BODY_ROW) };
const unsigned g_spu_nbodies = sizeof g_spu_bodies / sizeof g_spu_bodies[0];

#define JOB_ROW(name, ea, code_end) {name, name##_range, name##_sig, ea, code_end},
const SpuJob g_spu_jobs[] = { SPU_JOBS(JOB_ROW) };
const unsigned g_spu_njobs = sizeof g_spu_jobs / sizeof g_spu_jobs[0];
