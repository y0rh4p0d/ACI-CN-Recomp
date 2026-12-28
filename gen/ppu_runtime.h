#pragma once
#include <stdint.h>
#include <string.h>
#include <immintrin.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef union PPUVec {
    uint32_t u32[4];
    int32_t  s32[4];
    float    f32[4];
    __m128i  i;
    __m128   f;
} PPUVec;

typedef struct PPUContext {
    uint64_t r[32];
    double   f[32];
    PPUVec   v[32];
    uint8_t  cr[8];
    uint64_t lr, ctr;
    uint8_t  ca, ov, so;
    uint32_t fpscr, vrsave;
    uint32_t reserve_addr;
    int32_t  reserve_seq;
    uint64_t reserve_value;
    uint8_t  reserve_valid;
    uint32_t resume_pc;
} PPUContext;

typedef void (*PPCFunc)(PPUContext*, uint8_t*);

int     ppu_lookup_init(void);
PPCFunc ppu_lookup(uint32_t addr);
PPCFunc ppu_lookup_ex(uint32_t addr, PPUContext* ctx);

void ppu_unimpl(const char* what, uint32_t addr);

void ppu_hle(uint32_t nid, const char* lib, const char* name, PPUContext* ctx, uint8_t* base);
void ppu_miss(uint32_t addr);
void ppu_lookup_miss(uint32_t addr);
int ppu_acipatch(uint32_t* n);
void ppu_rt_init(uint8_t* base, uint64_t size);
void ppu_syscall(PPUContext* ctx, uint8_t* base);
extern __declspec(thread) volatile uint32_t g_curfn;
void ppu_dbg_bctr(PPUContext* ctx, uint32_t addr);
extern volatile int g_trace_n;
void ppu_trace_hit(uint32_t addr, PPUContext* ctx);
#define PPU_CURFN(a)        (g_curfn=(a), (void)(__builtin_expect(g_trace_n,0) ? (ppu_trace_hit((a),ctx),0) : 0))
#define PPU_ENTER(a)        do{ __builtin_assume_separate_storage(ctx,base); PPU_CURFN(a); }while(0)
#define PPU_LWSYNC()        __atomic_signal_fence(__ATOMIC_SEQ_CST)
#define PPU_SYNC()          _mm_mfence()
#ifdef PPU_TRACE
  #define PPU_DBG_BCTR(c,a)   ppu_dbg_bctr((c),(a))
#else
  #define PPU_DBG_BCTR(c,a)   ((void)0)
#endif
uint64_t ppu_timebase(void);

uint32_t ppu_lwarx(PPUContext* ctx, uint8_t* base, uint32_t ea);
uint64_t ppu_ldarx(PPUContext* ctx, uint8_t* base, uint32_t ea);
void     ppu_stwcx(PPUContext* ctx, uint8_t* base, uint32_t ea, uint32_t v);
void     ppu_stdcx(PPUContext* ctx, uint8_t* base, uint32_t ea, uint64_t v);

static inline uint8_t  PPU_LB(uint8_t* b, uint32_t ea){ return b[ea]; }
static inline uint16_t PPU_LH(uint8_t* b, uint32_t ea){ uint16_t v; memcpy(&v,b+ea,2); return __builtin_bswap16(v); }
static inline uint32_t PPU_LW(uint8_t* b, uint32_t ea){ uint32_t v; memcpy(&v,b+ea,4); return __builtin_bswap32(v); }
static inline uint64_t PPU_LD(uint8_t* b, uint32_t ea){ uint64_t v; memcpy(&v,b+ea,8); return __builtin_bswap64(v); }
static inline void PPU_STB(uint8_t* b, uint32_t ea, uint8_t  v){ b[ea]=v; }
static inline void PPU_STH(uint8_t* b, uint32_t ea, uint16_t v){ v=__builtin_bswap16(v); memcpy(b+ea,&v,2); }
static inline void PPU_STW(uint8_t* b, uint32_t ea, uint32_t v){ v=__builtin_bswap32(v); memcpy(b+ea,&v,4); }
static inline void PPU_STD(uint8_t* b, uint32_t ea, uint64_t v){ v=__builtin_bswap64(v); memcpy(b+ea,&v,8); }

static inline float  PPU_LFS(uint8_t* b, uint32_t ea){ uint32_t u=PPU_LW(b,ea); float f; memcpy(&f,&u,4); return f; }
static inline double PPU_LFD(uint8_t* b, uint32_t ea){ uint64_t u=PPU_LD(b,ea); double f; memcpy(&f,&u,8); return f; }
static inline void   PPU_STFS(uint8_t* b, uint32_t ea, float f){ uint32_t u; memcpy(&u,&f,4); PPU_STW(b,ea,u); }
static inline void   PPU_STFD(uint8_t* b, uint32_t ea, double f){ uint64_t u; memcpy(&u,&f,8); PPU_STD(b,ea,u); }

typedef volatile uint16_t __attribute__((aligned(1),may_alias)) PPUWait16;
typedef volatile uint32_t __attribute__((aligned(1),may_alias)) PPUWait32;
typedef volatile uint64_t __attribute__((aligned(1),may_alias)) PPUWait64;
typedef volatile __m128i  __attribute__((aligned(1),may_alias)) PPUWait128;
static inline uint8_t  PPU_LB_V(uint8_t* b, uint32_t ea){ return *(volatile uint8_t*)(b+ea); }
static inline uint16_t PPU_LH_V(uint8_t* b, uint32_t ea){ return __builtin_bswap16(*(PPUWait16*)(b+ea)); }
static inline uint32_t PPU_LW_V(uint8_t* b, uint32_t ea){ return __builtin_bswap32(*(PPUWait32*)(b+ea)); }
static inline uint64_t PPU_LD_V(uint8_t* b, uint32_t ea){ return __builtin_bswap64(*(PPUWait64*)(b+ea)); }
static inline void PPU_STB_V(uint8_t* b, uint32_t ea, uint8_t  v){ *(volatile uint8_t*)(b+ea)=v; }
static inline void PPU_STH_V(uint8_t* b, uint32_t ea, uint16_t v){ *(PPUWait16*)(b+ea)=__builtin_bswap16(v); }
static inline void PPU_STW_V(uint8_t* b, uint32_t ea, uint32_t v){ *(PPUWait32*)(b+ea)=__builtin_bswap32(v); }
static inline void PPU_STD_V(uint8_t* b, uint32_t ea, uint64_t v){ *(PPUWait64*)(b+ea)=__builtin_bswap64(v); }
static inline float  PPU_LFS_V(uint8_t* b, uint32_t ea){ uint32_t u=PPU_LW_V(b,ea); float f; memcpy(&f,&u,4); return f; }
static inline double PPU_LFD_V(uint8_t* b, uint32_t ea){ uint64_t u=PPU_LD_V(b,ea); double f; memcpy(&f,&u,8); return f; }
static inline void   PPU_STFS_V(uint8_t* b, uint32_t ea, float f){ uint32_t u; memcpy(&u,&f,4); PPU_STW_V(b,ea,u); }
static inline void   PPU_STFD_V(uint8_t* b, uint32_t ea, double f){ uint64_t u; memcpy(&u,&f,8); PPU_STD_V(b,ea,u); }

#define PPU_BYTES_ _mm_setr_epi8(3,2,1,0,7,6,5,4,11,10,9,8,15,14,13,12)
static inline __m128i ppu_swap_(__m128i v){ return _mm_shuffle_epi8(v,PPU_BYTES_); }
static inline __m128i ppu_shl_(__m128i raw, uint32_t n){
    return _mm_shuffle_epi8(raw,_mm_add_epi8(PPU_BYTES_,_mm_set1_epi8((char)(n+0x70))));
}
static inline __m128i ppu_shr_(__m128i raw, uint32_t n){
    return _mm_shuffle_epi8(raw,_mm_sub_epi8(PPU_BYTES_,_mm_set1_epi8((char)n)));
}
static inline void PPU_LVX(PPUVec* d, uint8_t* b, uint32_t ea){ d->i=ppu_swap_(_mm_loadu_si128((const __m128i*)(b+(ea&~15u)))); }
static inline void PPU_STVX(const PPUVec* s, uint8_t* b, uint32_t ea){ _mm_storeu_si128((__m128i*)(b+(ea&~15u)),ppu_swap_(s->i)); }
static inline void PPU_LVLX(PPUVec* d, uint8_t* b, uint32_t ea){ d->i=ppu_shl_(_mm_loadu_si128((const __m128i*)(b+(ea&~15u))),ea&15); }
static inline void PPU_LVRX(PPUVec* d, uint8_t* b, uint32_t ea){ d->i=ppu_shr_(_mm_loadu_si128((const __m128i*)(b+(ea&~15u))),16-(ea&15)); }
static inline void PPU_LVX_V(PPUVec* d, uint8_t* b, uint32_t ea){ d->i=ppu_swap_(*(PPUWait128*)(b+(ea&~15u))); }
static inline void PPU_STVX_V(const PPUVec* s, uint8_t* b, uint32_t ea){ *(PPUWait128*)(b+(ea&~15u))=ppu_swap_(s->i); }
static inline void PPU_LVLX_V(PPUVec* d, uint8_t* b, uint32_t ea){ d->i=ppu_shl_(*(PPUWait128*)(b+(ea&~15u)),ea&15); }
static inline void PPU_LVRX_V(PPUVec* d, uint8_t* b, uint32_t ea){ d->i=ppu_shr_(*(PPUWait128*)(b+(ea&~15u)),16-(ea&15)); }

static inline double ppu_bits_(uint64_t u){ double d; memcpy(&d,&u,8); return d; }
static inline double ppu_fctiw(double b, int toward_zero){
    int32_t v = toward_zero ? _mm_cvttsd_si32(_mm_set_sd(b)) : _mm_cvtsd_si32(_mm_set_sd(b));
    if (v==(-2147483647-1) && b>0) v=2147483647;
    return ppu_bits_((uint32_t)v);
}
static inline double ppu_fctid(double b, int toward_zero){
    int64_t v = toward_zero ? _mm_cvttsd_si64(_mm_set_sd(b)) : _mm_cvtsd_si64(_mm_set_sd(b));
    if (v==(-9223372036854775807ll-1) && b>0) v=9223372036854775807ll;
    return ppu_bits_((uint64_t)v);
}

static inline void ppu_setcrf_s(PPUContext* c, int n, int64_t a, int64_t b){
    c->cr[n] = (uint8_t)((a<b?8:a>b?4:2) | (c->so?1:0));
}
static inline void ppu_setcrf_u(PPUContext* c, int n, uint64_t a, uint64_t b){
    c->cr[n] = (uint8_t)((a<b?8:a>b?4:2) | (c->so?1:0));
}
static inline void ppu_cr0(PPUContext* c, int64_t v){ ppu_setcrf_s(c, 0, v, 0); }

static inline uint32_t ppu_crbit(PPUContext* c, int b){
    return (c->cr[b>>2] >> (3-(b&3))) & 1;
}
static inline void ppu_setcrbit(PPUContext* c, int b, uint32_t v){
    uint8_t m = (uint8_t)(1 << (3-(b&3)));
    if (v) c->cr[b>>2] |= m; else c->cr[b>>2] &= (uint8_t)~m;
}

static inline uint32_t ppu_rotl32(uint32_t x, uint32_t n){ n&=31; return n? (x<<n)|(x>>(32-n)) : x; }
static inline uint64_t ppu_rotl64(uint64_t x, uint32_t n){ n&=63; return n? (x<<n)|(x>>(64-n)) : x; }
static inline uint32_t ppu_mask32(uint32_t mb, uint32_t me){
    uint32_t begin = 0xFFFFFFFFu >> mb;
    uint32_t end   = 0xFFFFFFFFu << (31 - me);
    return (mb <= me) ? (begin & end) : (begin | end);
}
static inline uint64_t ppu_mask64(uint32_t mb, uint32_t me){
    uint64_t begin = ~0ull >> mb;
    uint64_t end   = ~0ull << (63 - me);
    return (mb <= me) ? (begin & end) : (begin | end);
}

static inline uint8_t ppu_vb(const PPUVec* v, int j){
    return (uint8_t)(v->u32[j>>2] >> (8*(3-(j&3))));
}
static inline void ppu_vsb(PPUVec* v, int j, uint8_t b){
    int sh = 8*(3-(j&3)); uint32_t m = 0xFFu<<sh;
    v->u32[j>>2] = (v->u32[j>>2] & ~m) | ((uint32_t)b<<sh);
}
static inline void ppu_vperm(PPUVec* d, const PPUVec* a, const PPUVec* b, const PPUVec* c){
    __m128i at=_mm_xor_si128(_mm_and_si128(c->i,_mm_set1_epi8(15)),_mm_set1_epi8(3));
    d->i=_mm_blendv_epi8(_mm_shuffle_epi8(a->i,at),_mm_shuffle_epi8(b->i,at),_mm_slli_epi16(c->i,3));
}
#define ppu_vsldoi(d,a,b,n) ((d)->i=ppu_swap_(_mm_alignr_epi8(ppu_swap_((b)->i),ppu_swap_((a)->i),(n))))
static inline void ppu_lvsl(PPUVec* d, uint32_t ea){ d->i=_mm_add_epi8(PPU_BYTES_,_mm_set1_epi8((char)(ea&15))); }
static inline void ppu_lvsr(PPUVec* d, uint32_t ea){ d->i=_mm_add_epi8(PPU_BYTES_,_mm_set1_epi8((char)(16-(ea&15)))); }

#define PPU_VI2(name,op) static inline void ppu_##name(PPUVec* d, const PPUVec* a, const PPUVec* b){ d->i=op(a->i,b->i); }
#define PPU_VF2(name,op) static inline void ppu_##name(PPUVec* d, const PPUVec* a, const PPUVec* b){ d->f=op(a->f,b->f); }
#define PPU_VFLIP(name,op,top) static inline void ppu_##name(PPUVec* d, const PPUVec* a, const PPUVec* b){ d->i=op(_mm_xor_si128(a->i,top),_mm_xor_si128(b->i,top)); }
PPU_VI2(vaddubm,_mm_add_epi8)   PPU_VI2(vadduhm,_mm_add_epi16)  PPU_VI2(vadduwm,_mm_add_epi32)
PPU_VI2(vsububm,_mm_sub_epi8)   PPU_VI2(vsubuhm,_mm_sub_epi16)  PPU_VI2(vsubuwm,_mm_sub_epi32)
PPU_VI2(vaddubs,_mm_adds_epu8)  PPU_VI2(vadduhs,_mm_adds_epu16) PPU_VI2(vaddsbs,_mm_adds_epi8) PPU_VI2(vaddshs,_mm_adds_epi16)
PPU_VI2(vsububs,_mm_subs_epu8)  PPU_VI2(vsubuhs,_mm_subs_epu16) PPU_VI2(vsubsbs,_mm_subs_epi8) PPU_VI2(vsubshs,_mm_subs_epi16)
PPU_VI2(vavgub,_mm_avg_epu8)    PPU_VI2(vavguh,_mm_avg_epu16)
PPU_VI2(vmaxub,_mm_max_epu8)    PPU_VI2(vmaxuh,_mm_max_epu16)   PPU_VI2(vmaxuw,_mm_max_epu32)
PPU_VI2(vmaxsb,_mm_max_epi8)    PPU_VI2(vmaxsh,_mm_max_epi16)   PPU_VI2(vmaxsw,_mm_max_epi32)
PPU_VI2(vminub,_mm_min_epu8)    PPU_VI2(vminuh,_mm_min_epu16)   PPU_VI2(vminuw,_mm_min_epu32)
PPU_VI2(vminsb,_mm_min_epi8)    PPU_VI2(vminsh,_mm_min_epi16)   PPU_VI2(vminsw,_mm_min_epi32)
PPU_VI2(vand,_mm_and_si128)     PPU_VI2(vor,_mm_or_si128)       PPU_VI2(vxor,_mm_xor_si128)
PPU_VI2(vcmpequb,_mm_cmpeq_epi8) PPU_VI2(vcmpequh,_mm_cmpeq_epi16) PPU_VI2(vcmpequw,_mm_cmpeq_epi32)
PPU_VI2(vcmpgtsb,_mm_cmpgt_epi8) PPU_VI2(vcmpgtsh,_mm_cmpgt_epi16) PPU_VI2(vcmpgtsw,_mm_cmpgt_epi32)
PPU_VFLIP(vcmpgtub,_mm_cmpgt_epi8,_mm_set1_epi8((char)0x80))
PPU_VFLIP(vcmpgtuh,_mm_cmpgt_epi16,_mm_set1_epi16((short)0x8000))
PPU_VFLIP(vcmpgtuw,_mm_cmpgt_epi32,_mm_set1_epi32((int)0x80000000u))
PPU_VI2(vmrghw,_mm_unpacklo_epi32) PPU_VI2(vmrglw,_mm_unpackhi_epi32)
PPU_VF2(vaddfp,_mm_add_ps) PPU_VF2(vsubfp,_mm_sub_ps) PPU_VF2(vmaxfp,_mm_max_ps) PPU_VF2(vminfp,_mm_min_ps)
PPU_VF2(vcmpeqfp,_mm_cmpeq_ps) PPU_VF2(vcmpgtfp,_mm_cmpgt_ps) PPU_VF2(vcmpgefp,_mm_cmpge_ps)
#undef PPU_VI2
#undef PPU_VF2
#undef PPU_VFLIP
static inline void ppu_vandc(PPUVec* d, const PPUVec* a, const PPUVec* b){ d->i=_mm_andnot_si128(b->i,a->i); }
static inline void ppu_vnor(PPUVec* d, const PPUVec* a, const PPUVec* b){ d->i=_mm_xor_si128(_mm_or_si128(a->i,b->i),_mm_set1_epi32(-1)); }
static inline void ppu_vsel(PPUVec* d, const PPUVec* a, const PPUVec* b, const PPUVec* c){ d->i=_mm_or_si128(_mm_andnot_si128(c->i,a->i),_mm_and_si128(c->i,b->i)); }
static inline void ppu_vmaddfp(PPUVec* d, const PPUVec* a, const PPUVec* b, const PPUVec* c){ d->f=_mm_fmadd_ps(a->f,c->f,b->f); }
static inline void ppu_vnmsubfp(PPUVec* d, const PPUVec* a, const PPUVec* b, const PPUVec* c){ d->f=_mm_fnmadd_ps(a->f,c->f,b->f); }
static inline void ppu_vslw(PPUVec* d, const PPUVec* a, const PPUVec* b){ d->i=_mm_sllv_epi32(a->i,_mm_and_si128(b->i,_mm_set1_epi32(31))); }
static inline void ppu_vsrw(PPUVec* d, const PPUVec* a, const PPUVec* b){ d->i=_mm_srlv_epi32(a->i,_mm_and_si128(b->i,_mm_set1_epi32(31))); }
static inline void ppu_vsraw(PPUVec* d, const PPUVec* a, const PPUVec* b){ d->i=_mm_srav_epi32(a->i,_mm_and_si128(b->i,_mm_set1_epi32(31))); }
static inline void ppu_vmrghb(PPUVec* d, const PPUVec* a, const PPUVec* b){ d->i=ppu_swap_(_mm_unpacklo_epi8(ppu_swap_(a->i),ppu_swap_(b->i))); }
static inline void ppu_vmrglb(PPUVec* d, const PPUVec* a, const PPUVec* b){ d->i=ppu_swap_(_mm_unpackhi_epi8(ppu_swap_(a->i),ppu_swap_(b->i))); }
static inline void ppu_vmrghh(PPUVec* d, const PPUVec* a, const PPUVec* b){ d->i=ppu_swap_(_mm_unpacklo_epi16(ppu_swap_(a->i),ppu_swap_(b->i))); }
static inline void ppu_vmrglh(PPUVec* d, const PPUVec* a, const PPUVec* b){ d->i=ppu_swap_(_mm_unpackhi_epi16(ppu_swap_(a->i),ppu_swap_(b->i))); }
static inline uint8_t ppu_vcr6(const PPUVec* v){ int m=_mm_movemask_epi8(v->i); return (uint8_t)(m==0xffff?8:m==0?2:0); }
static inline void ppu_vspltb(PPUVec* d, const PPUVec* b, int n){ d->i=_mm_shuffle_epi8(b->i,_mm_set1_epi8((char)((n&15)^3))); }
static inline void ppu_vsplth(PPUVec* d, const PPUVec* b, int n){ int k=((n&7)^1)*2; d->i=_mm_shuffle_epi8(b->i,_mm_set1_epi16((short)(k|(k+1)<<8))); }
static inline void ppu_vspltw(PPUVec* d, const PPUVec* b, int n){ d->i=_mm_set1_epi32((int)b->u32[n&3]); }
static inline void ppu_vspltisb(PPUVec* d, int v){ d->i=_mm_set1_epi8((char)v); }
static inline void ppu_vspltish(PPUVec* d, int v){ d->i=_mm_set1_epi16((short)v); }
static inline void ppu_vspltisw(PPUVec* d, int v){ d->i=_mm_set1_epi32(v); }
static inline void ppu_vrefp(PPUVec* d, const PPUVec* b){ d->f=_mm_div_ps(_mm_set1_ps(1.0f),b->f); }
static inline void ppu_vrsqrtefp(PPUVec* d, const PPUVec* b){ d->f=_mm_div_ps(_mm_set1_ps(1.0f),_mm_sqrt_ps(b->f)); }
static inline void ppu_vrfin(PPUVec* d, const PPUVec* b){ d->f=_mm_round_ps(b->f,_MM_FROUND_TO_NEAREST_INT|_MM_FROUND_NO_EXC); }
static inline void ppu_vrfiz(PPUVec* d, const PPUVec* b){ d->f=_mm_round_ps(b->f,_MM_FROUND_TO_ZERO|_MM_FROUND_NO_EXC); }
static inline void ppu_vrfip(PPUVec* d, const PPUVec* b){ d->f=_mm_round_ps(b->f,_MM_FROUND_TO_POS_INF|_MM_FROUND_NO_EXC); }
static inline void ppu_vrfim(PPUVec* d, const PPUVec* b){ d->f=_mm_round_ps(b->f,_MM_FROUND_TO_NEG_INF|_MM_FROUND_NO_EXC); }
static inline void ppu_vcfsx(PPUVec* d, const PPUVec* b, int n){ d->f=_mm_mul_ps(_mm_cvtepi32_ps(b->i),_mm_set1_ps(1.0f/(float)(1u<<n))); }
static inline void ppu_vcfux(PPUVec* d, const PPUVec* b, int n){ for(int k=0;k<4;k++) d->f32[k]=(float)b->u32[k]/(float)(1u<<n); }
static inline void ppu_vctsxs(PPUVec* d, const PPUVec* b, int n){
    __m128 v=_mm_mul_ps(b->f,_mm_set1_ps((float)(1u<<n)));
    __m128i high=_mm_castps_si128(_mm_cmpge_ps(v,_mm_set1_ps(2147483648.0f))), number=_mm_castps_si128(_mm_cmpord_ps(v,v));
    d->i=_mm_and_si128(_mm_xor_si128(_mm_cvttps_epi32(v),high),number);
}
static inline void ppu_vctuxs(PPUVec* d, const PPUVec* b, int n){
    for(int k=0;k<4;k++){ double v=(double)b->f32[k]*(double)(1u<<n); d->u32[k]=!(v>0)?0u:v>=4294967295.0?0xFFFFFFFFu:(uint32_t)v; }
}

static inline uint16_t ppu_vh(const PPUVec* v, int j){
    return (uint16_t)(v->u32[j>>1] >> (16*(1-(j&1))));
}
static inline void ppu_vsh(PPUVec* v, int j, uint16_t h){
    int sh = 16*(1-(j&1)); uint32_t m = 0xFFFFu<<sh;
    v->u32[j>>1] = (v->u32[j>>1] & ~m) | ((uint32_t)h<<sh);
}

static inline uint8_t  ppu_satub(int32_t v){ return v<0?0:v>255?255:(uint8_t)v; }
static inline int8_t   ppu_satsb(int32_t v){ return v<-128?-128:v>127?127:(int8_t)v; }
static inline uint16_t ppu_satuh(int32_t v){ return v<0?0:v>65535?65535:(uint16_t)v; }
static inline int16_t  ppu_satsh(int32_t v){ return v<-32768?-32768:v>32767?32767:(int16_t)v; }
static inline uint32_t ppu_satuw(int64_t v){ return v<0?0u:v>0xFFFFFFFFll?0xFFFFFFFFu:(uint32_t)v; }
static inline int32_t  ppu_satsw(int64_t v){ return v<-2147483648ll?(int32_t)-2147483648ll:v>2147483647ll?2147483647:(int32_t)v; }

static inline void ppu_vpkuhum(PPUVec* d, const PPUVec* a, const PPUVec* b){
    PPUVec r; for(int j=0;j<8;j++){ ppu_vsb(&r,j,(uint8_t)ppu_vh(a,j)); ppu_vsb(&r,8+j,(uint8_t)ppu_vh(b,j)); } *d=r;
}
static inline void ppu_vpkuwum(PPUVec* d, const PPUVec* a, const PPUVec* b){
    PPUVec r; for(int j=0;j<4;j++){ ppu_vsh(&r,j,(uint16_t)a->u32[j]); ppu_vsh(&r,4+j,(uint16_t)b->u32[j]); } *d=r;
}
static inline void ppu_vpkuhus(PPUVec* d, const PPUVec* a, const PPUVec* b){
    PPUVec r; for(int j=0;j<8;j++){ uint16_t x=ppu_vh(a,j),y=ppu_vh(b,j);
        ppu_vsb(&r,j,   x>255?255:(uint8_t)x); ppu_vsb(&r,8+j, y>255?255:(uint8_t)y); } *d=r;
}
static inline void ppu_vpkuwus(PPUVec* d, const PPUVec* a, const PPUVec* b){
    PPUVec r; for(int j=0;j<4;j++){ uint32_t x=a->u32[j],y=b->u32[j];
        ppu_vsh(&r,j,   x>65535?65535:(uint16_t)x); ppu_vsh(&r,4+j, y>65535?65535:(uint16_t)y); } *d=r;
}
static inline void ppu_vpkshus(PPUVec* d, const PPUVec* a, const PPUVec* b){
    PPUVec r; for(int j=0;j<8;j++){ int16_t x=(int16_t)ppu_vh(a,j),y=(int16_t)ppu_vh(b,j);
        ppu_vsb(&r,j,ppu_satub(x)); ppu_vsb(&r,8+j,ppu_satub(y)); } *d=r;
}
static inline void ppu_vpkswus(PPUVec* d, const PPUVec* a, const PPUVec* b){
    PPUVec r; for(int j=0;j<4;j++){ int32_t x=a->s32[j],y=b->s32[j];
        ppu_vsh(&r,j,ppu_satuh(x)); ppu_vsh(&r,4+j,ppu_satuh(y)); } *d=r;
}
static inline void ppu_vpkshss(PPUVec* d, const PPUVec* a, const PPUVec* b){
    PPUVec r; for(int j=0;j<8;j++){ int16_t x=(int16_t)ppu_vh(a,j),y=(int16_t)ppu_vh(b,j);
        ppu_vsb(&r,j,(uint8_t)ppu_satsb(x)); ppu_vsb(&r,8+j,(uint8_t)ppu_satsb(y)); } *d=r;
}
static inline void ppu_vpkswss(PPUVec* d, const PPUVec* a, const PPUVec* b){
    PPUVec r; for(int j=0;j<4;j++){ int32_t x=a->s32[j],y=b->s32[j];
        ppu_vsh(&r,j,(uint16_t)ppu_satsh(x)); ppu_vsh(&r,4+j,(uint16_t)ppu_satsh(y)); } *d=r;
}
static inline void ppu_vpkpx(PPUVec* d, const PPUVec* a, const PPUVec* b){
    PPUVec r; for(int j=0;j<4;j++){
        uint32_t x=a->u32[j], y=b->u32[j];
        uint16_t px=(uint16_t)(((x>>24)&1)<<15 | ((x>>19)&0x1f)<<10 | ((x>>11)&0x1f)<<5 | ((x>>3)&0x1f));
        uint16_t py=(uint16_t)(((y>>24)&1)<<15 | ((y>>19)&0x1f)<<10 | ((y>>11)&0x1f)<<5 | ((y>>3)&0x1f));
        ppu_vsh(&r,j,px); ppu_vsh(&r,4+j,py); } *d=r;
}
static inline void ppu_vupkhsb(PPUVec* d, const PPUVec* b){
    PPUVec r; for(int j=0;j<8;j++) ppu_vsh(&r,j,(uint16_t)(int16_t)(int8_t)ppu_vb(b,j)); *d=r;
}
static inline void ppu_vupklsb(PPUVec* d, const PPUVec* b){
    PPUVec r; for(int j=0;j<8;j++) ppu_vsh(&r,j,(uint16_t)(int16_t)(int8_t)ppu_vb(b,8+j)); *d=r;
}
static inline void ppu_vupkhsh(PPUVec* d, const PPUVec* b){
    PPUVec r; for(int j=0;j<4;j++) r.u32[j]=(uint32_t)(int32_t)(int16_t)ppu_vh(b,j); *d=r;
}
static inline void ppu_vupklsh(PPUVec* d, const PPUVec* b){
    PPUVec r; for(int j=0;j<4;j++) r.u32[j]=(uint32_t)(int32_t)(int16_t)ppu_vh(b,4+j); *d=r;
}
static inline void ppu_vupkhpx(PPUVec* d, const PPUVec* b){
    PPUVec r; for(int j=0;j<4;j++){ uint16_t p=ppu_vh(b,j);
        r.u32[j]=(uint32_t)((p&0x8000)?0xFF000000u:0u)|(uint32_t)((p>>10)&0x1f)<<16|(uint32_t)((p>>5)&0x1f)<<8|(uint32_t)(p&0x1f); } *d=r;
}
static inline void ppu_vupklpx(PPUVec* d, const PPUVec* b){
    PPUVec r; for(int j=0;j<4;j++){ uint16_t p=ppu_vh(b,4+j);
        r.u32[j]=(uint32_t)((p&0x8000)?0xFF000000u:0u)|(uint32_t)((p>>10)&0x1f)<<16|(uint32_t)((p>>5)&0x1f)<<8|(uint32_t)(p&0x1f); } *d=r;
}
static inline void ppu_vmule(PPUVec* d, const PPUVec* a, const PPUVec* b, int half, int sign, int odd){
    PPUVec r;
    if (half){
        for(int j=0;j<4;j++){ int k=2*j+odd;
            if (sign) r.s32[j]=(int32_t)(int16_t)ppu_vh(a,k)*(int32_t)(int16_t)ppu_vh(b,k);
            else      r.u32[j]=(uint32_t)ppu_vh(a,k)*(uint32_t)ppu_vh(b,k); }
    } else {
        for(int j=0;j<8;j++){ int k=2*j+odd;
            if (sign) ppu_vsh(&r,j,(uint16_t)((int16_t)((int8_t)ppu_vb(a,k)*(int16_t)(int8_t)ppu_vb(b,k))));
            else      ppu_vsh(&r,j,(uint16_t)((uint16_t)ppu_vb(a,k)*(uint16_t)ppu_vb(b,k))); }
    }
    *d=r;
}
static inline void ppu_vmsumubm(PPUVec* d, const PPUVec* a, const PPUVec* b, const PPUVec* c){
    PPUVec r; for(int j=0;j<4;j++){ uint32_t s=c->u32[j];
        for(int k=0;k<4;k++) s+=(uint32_t)ppu_vb(a,4*j+k)*(uint32_t)ppu_vb(b,4*j+k);
        r.u32[j]=s; } *d=r;
}
static inline void ppu_vmsummbm(PPUVec* d, const PPUVec* a, const PPUVec* b, const PPUVec* c){
    PPUVec r; for(int j=0;j<4;j++){ int32_t s=c->s32[j];
        for(int k=0;k<4;k++) s+=(int32_t)(int8_t)ppu_vb(a,4*j+k)*(int32_t)ppu_vb(b,4*j+k);
        r.s32[j]=s; } *d=r;
}
static inline void ppu_vmsumuhm(PPUVec* d, const PPUVec* a, const PPUVec* b, const PPUVec* c){
    PPUVec r; for(int j=0;j<4;j++){ uint32_t s=c->u32[j];
        for(int k=0;k<2;k++) s+=(uint32_t)ppu_vh(a,2*j+k)*(uint32_t)ppu_vh(b,2*j+k);
        r.u32[j]=s; } *d=r;
}
static inline void ppu_vmsumshm(PPUVec* d, const PPUVec* a, const PPUVec* b, const PPUVec* c){
    PPUVec r; for(int j=0;j<4;j++){ int32_t s=c->s32[j];
        for(int k=0;k<2;k++) s+=(int32_t)(int16_t)ppu_vh(a,2*j+k)*(int32_t)(int16_t)ppu_vh(b,2*j+k);
        r.s32[j]=s; } *d=r;
}
static inline void ppu_vmsumuhs(PPUVec* d, const PPUVec* a, const PPUVec* b, const PPUVec* c){
    PPUVec r; for(int j=0;j<4;j++){ uint64_t s=c->u32[j];
        for(int k=0;k<2;k++) s+=(uint64_t)ppu_vh(a,2*j+k)*(uint64_t)ppu_vh(b,2*j+k);
        r.u32[j]=s>0xFFFFFFFFull?0xFFFFFFFFu:(uint32_t)s; } *d=r;
}
static inline void ppu_vmsumshs(PPUVec* d, const PPUVec* a, const PPUVec* b, const PPUVec* c){
    PPUVec r; for(int j=0;j<4;j++){ int64_t s=c->s32[j];
        for(int k=0;k<2;k++) s+=(int64_t)(int16_t)ppu_vh(a,2*j+k)*(int64_t)(int16_t)ppu_vh(b,2*j+k);
        r.s32[j]=ppu_satsw(s); } *d=r;
}
static inline void ppu_vmladduhm(PPUVec* d, const PPUVec* a, const PPUVec* b, const PPUVec* c){
    PPUVec r; for(int j=0;j<8;j++)
        ppu_vsh(&r,j,(uint16_t)((uint32_t)ppu_vh(a,j)*(uint32_t)ppu_vh(b,j)+(uint32_t)ppu_vh(c,j)));
    *d=r;
}
static inline void ppu_vmhaddshs(PPUVec* d, const PPUVec* a, const PPUVec* b, const PPUVec* c){
    PPUVec r; for(int j=0;j<8;j++){
        int32_t p=((int32_t)(int16_t)ppu_vh(a,j)*(int32_t)(int16_t)ppu_vh(b,j))>>15;
        ppu_vsh(&r,j,(uint16_t)ppu_satsh(p+(int32_t)(int16_t)ppu_vh(c,j))); } *d=r;
}
static inline void ppu_vmhraddshs(PPUVec* d, const PPUVec* a, const PPUVec* b, const PPUVec* c){
    PPUVec r; for(int j=0;j<8;j++){
        int32_t p=(((int32_t)(int16_t)ppu_vh(a,j)*(int32_t)(int16_t)ppu_vh(b,j))+0x4000)>>15;
        ppu_vsh(&r,j,(uint16_t)ppu_satsh(p+(int32_t)(int16_t)ppu_vh(c,j))); } *d=r;
}
static inline void ppu_vsumsws(PPUVec* d, const PPUVec* a, const PPUVec* b){
    int64_t s=b->s32[3]; for(int j=0;j<4;j++) s+=a->s32[j];
    PPUVec r; r.u32[0]=r.u32[1]=r.u32[2]=0; r.s32[3]=ppu_satsw(s); *d=r;
}
static inline void ppu_vsum2sws(PPUVec* d, const PPUVec* a, const PPUVec* b){
    PPUVec r; r.u32[0]=r.u32[2]=0;
    { int64_t s=(int64_t)b->s32[1]+a->s32[0]+a->s32[1]; r.s32[1]=ppu_satsw(s); }
    { int64_t s=(int64_t)b->s32[3]+a->s32[2]+a->s32[3]; r.s32[3]=ppu_satsw(s); }
    *d=r;
}
static inline void ppu_vsum4ubs(PPUVec* d, const PPUVec* a, const PPUVec* b){
    PPUVec r; for(int j=0;j<4;j++){ uint64_t s=b->u32[j];
        for(int k=0;k<4;k++) s+=ppu_vb(a,4*j+k);
        r.u32[j]=s>0xFFFFFFFFull?0xFFFFFFFFu:(uint32_t)s; } *d=r;
}
static inline void ppu_vsum4sbs(PPUVec* d, const PPUVec* a, const PPUVec* b){
    PPUVec r; for(int j=0;j<4;j++){ int64_t s=b->s32[j];
        for(int k=0;k<4;k++) s+=(int8_t)ppu_vb(a,4*j+k);
        r.s32[j]=ppu_satsw(s); } *d=r;
}
static inline void ppu_vsum4shs(PPUVec* d, const PPUVec* a, const PPUVec* b){
    PPUVec r; for(int j=0;j<4;j++){ int64_t s=b->s32[j];
        for(int k=0;k<2;k++) s+=(int16_t)ppu_vh(a,2*j+k);
        r.s32[j]=ppu_satsw(s); } *d=r;
}
static inline void ppu_vslo(PPUVec* d, const PPUVec* a, const PPUVec* b){
    d->i=ppu_shl_(ppu_swap_(a->i),(b->u32[3]>>3)&15);
}
static inline void ppu_vsro(PPUVec* d, const PPUVec* a, const PPUVec* b){
    d->i=ppu_shr_(ppu_swap_(a->i),(b->u32[3]>>3)&15);
}
static inline void ppu_vsl(PPUVec* d, const PPUVec* a, const PPUVec* b){
    int sh=ppu_vb(b,15)&7; PPUVec r;
    for(int i=0;i<16;i++){ uint8_t hi=ppu_vb(a,i), lo=(i<15)?ppu_vb(a,i+1):0;
        ppu_vsb(&r,i,(uint8_t)((hi<<sh)|(sh?(lo>>(8-sh)):0))); } *d=r;
}
static inline void ppu_vsr(PPUVec* d, const PPUVec* a, const PPUVec* b){
    int sh=ppu_vb(b,15)&7; PPUVec r;
    for(int i=0;i<16;i++){ uint8_t lo=ppu_vb(a,i), hi=(i>0)?ppu_vb(a,i-1):0;
        ppu_vsb(&r,i,(uint8_t)((lo>>sh)|(sh?(hi<<(8-sh)):0))); } *d=r;
}

#ifdef __cplusplus
}
#endif
