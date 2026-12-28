#pragma once
#include <stdint.h>
#include <string.h>

#include <immintrin.h>
#define SPU_BSWAP_MASK _mm_setr_epi8(3,2,1,0,7,6,5,4,11,10,9,8,15,14,13,12)

typedef union {
    uint8_t  b[16];
    uint16_t h[8];
    uint32_t w[4];
    int32_t  sw[4];
    uint64_t d[2];
    float    fp[4];
    double   df[2];
    __m128i  v;
    __m128   f;
} SpuReg;

typedef struct {
    SpuReg   r[128];
    uint8_t* ls;
    uint32_t lsmask;
    uint32_t pc;
    uint32_t srr0;
    uint32_t dec;
    uint32_t fpscr_pad;
    void*    spu;
    int32_t  pc_bias;
} SPUContext;

#define SPU_LSMASK 0x3ffffu

#define SPU_L_(n, ...) { enum { i = n }; __VA_ARGS__ }
#define SPU_LANES4(...)  do{ SPU_L_(0,__VA_ARGS__) SPU_L_(1,__VA_ARGS__) SPU_L_(2,__VA_ARGS__) SPU_L_(3,__VA_ARGS__) }while(0)
#define SPU_LANES8(...)  do{ SPU_L_(0,__VA_ARGS__) SPU_L_(1,__VA_ARGS__) SPU_L_(2,__VA_ARGS__) SPU_L_(3,__VA_ARGS__) \
                             SPU_L_(4,__VA_ARGS__) SPU_L_(5,__VA_ARGS__) SPU_L_(6,__VA_ARGS__) SPU_L_(7,__VA_ARGS__) }while(0)
#define SPU_LANES16(...) do{ SPU_L_(0,__VA_ARGS__) SPU_L_(1,__VA_ARGS__) SPU_L_(2,__VA_ARGS__) SPU_L_(3,__VA_ARGS__) \
                             SPU_L_(4,__VA_ARGS__) SPU_L_(5,__VA_ARGS__) SPU_L_(6,__VA_ARGS__) SPU_L_(7,__VA_ARGS__) \
                             SPU_L_(8,__VA_ARGS__) SPU_L_(9,__VA_ARGS__) SPU_L_(10,__VA_ARGS__) SPU_L_(11,__VA_ARGS__) \
                             SPU_L_(12,__VA_ARGS__) SPU_L_(13,__VA_ARGS__) SPU_L_(14,__VA_ARGS__) SPU_L_(15,__VA_ARGS__) }while(0)

#define SPU_ENTER(c) __builtin_assume_separate_storage((c),(c)->ls)

static inline void spu_get_bytes(const SpuReg* r, uint8_t out[16]) {
    _mm_storeu_si128((__m128i*)out, _mm_shuffle_epi8(r->v, SPU_BSWAP_MASK));
}
static inline void spu_set_bytes(SpuReg* r, const uint8_t in[16]) {
    r->v = _mm_shuffle_epi8(_mm_loadu_si128((const __m128i*)in), SPU_BSWAP_MASK);
}

static inline uint64_t spu_getd64(const SpuReg* r, int j){
    return ((uint64_t)r->w[2*j] << 32) | r->w[2*j+1];
}
static inline void spu_setd64(SpuReg* r, int j, uint64_t v){
    r->w[2*j] = (uint32_t)(v >> 32); r->w[2*j+1] = (uint32_t)v;
}
static inline double spu_getdf(const SpuReg* r, int j){
    uint64_t u = spu_getd64(r, j); double d; memcpy(&d, &u, 8); return d;
}
static inline void spu_setdf(SpuReg* r, int j, double d){
    uint64_t u; memcpy(&u, &d, 8); spu_setd64(r, j, u);
}

static inline void spu_lq(const SPUContext* c, uint32_t ea, SpuReg* out) {
    out->v = _mm_shuffle_epi8(_mm_load_si128((const __m128i*)(c->ls + (ea & SPU_LSMASK & ~0xfu))), SPU_BSWAP_MASK);
}
static inline void spu_lq_wait(const SPUContext* c, uint32_t ea, SpuReg* out) {
    out->v = _mm_shuffle_epi8(*(const volatile __m128i*)(c->ls + (ea & SPU_LSMASK & ~0xfu)), SPU_BSWAP_MASK);
}
static inline void spu_stq(SPUContext* c, uint32_t ea, const SpuReg* in) {
    _mm_store_si128((__m128i*)(c->ls + (ea & SPU_LSMASK & ~0xfu)), _mm_shuffle_epi8(in->v, SPU_BSWAP_MASK));
}

static inline __m128i spu_pref(uint32_t w){ return _mm_insert_epi32(_mm_setzero_si128(), (int)w, 0); }
static inline __m128i spu_above_u32(__m128i a, __m128i b){ __m128i top=_mm_set1_epi32((int)0x80000000u); return _mm_cmpgt_epi32(_mm_xor_si128(a,top),_mm_xor_si128(b,top)); }
static inline __m128i spu_above_u16(__m128i a, __m128i b){ __m128i top=_mm_set1_epi16((short)0x8000); return _mm_cmpgt_epi16(_mm_xor_si128(a,top),_mm_xor_si128(b,top)); }
static inline __m128i spu_above_u8(__m128i a, __m128i b){ __m128i top=_mm_set1_epi8((char)0x80); return _mm_cmpgt_epi8(_mm_xor_si128(a,top),_mm_xor_si128(b,top)); }
static inline __m128i spu_not(__m128i a){ return _mm_xor_si128(a,_mm_set1_epi32(-1)); }
static inline __m128i spu_cg(__m128i a, __m128i b){ __m128i r=_mm_add_epi32(a,b); return _mm_andnot_si128(_mm_cmpeq_epi32(_mm_max_epu32(r,a),r),_mm_set1_epi32(1)); }
static inline __m128i spu_bg(__m128i a, __m128i b){ return _mm_and_si128(_mm_cmpeq_epi32(_mm_max_epu32(b,a),b),_mm_set1_epi32(1)); }

#define SPU_LOW16_ _mm_set1_epi32(0xffff)
#define SPU_HIGH16_ _mm_set1_epi32((int)0xffff0000u)
static inline __m128i spu_mpy(__m128i a, __m128i b){ return _mm_madd_epi16(a,_mm_and_si128(b,SPU_LOW16_)); }
static inline __m128i spu_mpyhh(__m128i a, __m128i b){ return _mm_madd_epi16(a,_mm_and_si128(b,SPU_HIGH16_)); }
static inline __m128i spu_mpyh(__m128i a, __m128i b){ return _mm_slli_epi32(_mm_mullo_epi16(_mm_srli_epi32(a,16),b),16); }
static inline __m128i spu_mpyu(__m128i a, __m128i b){ return _mm_blend_epi16(_mm_mullo_epi16(a,b),_mm_slli_epi32(_mm_mulhi_epu16(a,b),16),0xaa); }
static inline __m128i spu_mpyhhu(__m128i a, __m128i b){ return _mm_blend_epi16(_mm_srli_epi32(_mm_mullo_epi16(a,b),16),_mm_mulhi_epu16(a,b),0xaa); }

static inline __m128i spu_rot(__m128i a, __m128i b){ __m128i n=_mm_and_si128(b,_mm_set1_epi32(31)); return _mm_or_si128(_mm_sllv_epi32(a,n),_mm_srlv_epi32(a,_mm_sub_epi32(_mm_set1_epi32(32),n))); }
static inline __m128i spu_shl(__m128i a, __m128i b){ return _mm_sllv_epi32(a,_mm_and_si128(b,_mm_set1_epi32(63))); }
static inline __m128i spu_back_(__m128i b){ return _mm_and_si128(_mm_sub_epi32(_mm_setzero_si128(),b),_mm_set1_epi32(63)); }
static inline __m128i spu_rotm(__m128i a, __m128i b){ return _mm_srlv_epi32(a,spu_back_(b)); }
static inline __m128i spu_rotma(__m128i a, __m128i b){ return _mm_srav_epi32(a,spu_back_(b)); }

static inline __m128i spu_xswd(__m128i a){ return _mm_blend_epi16(a,_mm_shuffle_epi32(_mm_srai_epi32(a,31),_MM_SHUFFLE(3,3,1,1)),0x33); }
static inline __m128i spu_cntb(__m128i a){
    __m128i n=_mm_setr_epi8(0,1,1,2,1,2,2,3,1,2,2,3,2,3,3,4), low=_mm_set1_epi8(15);
    return _mm_add_epi8(_mm_shuffle_epi8(n,_mm_and_si128(a,low)),_mm_shuffle_epi8(n,_mm_and_si128(_mm_srli_epi16(a,4),low)));
}
static inline __m128i spu_bytesum_(__m128i a){ return _mm_madd_epi16(_mm_maddubs_epi16(a,_mm_set1_epi8(1)),_mm_set1_epi16(1)); }
static inline __m128i spu_sumb(__m128i a, __m128i b){ return _mm_or_si128(_mm_slli_epi32(spu_bytesum_(b),16),spu_bytesum_(a)); }
static inline __m128i spu_absdb(__m128i a, __m128i b){ return _mm_or_si128(_mm_subs_epu8(a,b),_mm_subs_epu8(b,a)); }
static inline __m128i spu_selb(__m128i a, __m128i b, __m128i m){ return _mm_or_si128(_mm_and_si128(m,b),_mm_andnot_si128(m,a)); }
static inline __m128i spu_orx(__m128i a){ a=_mm_or_si128(a,_mm_srli_si128(a,8)); a=_mm_or_si128(a,_mm_srli_si128(a,4)); return _mm_and_si128(a,_mm_setr_epi32(-1,0,0,0)); }
static inline __m128i spu_backwards_(__m128i a){ return _mm_shuffle_epi32(a,_MM_SHUFFLE(0,1,2,3)); }
static inline __m128i spu_gb(__m128i a){ return spu_pref((uint32_t)_mm_movemask_ps(_mm_castsi128_ps(spu_backwards_(_mm_slli_epi32(a,31))))); }
static inline __m128i spu_gbh(__m128i a){ return spu_pref((uint32_t)_mm_movemask_epi8(_mm_packs_epi16(spu_backwards_(_mm_slli_epi16(a,15)),_mm_setzero_si128()))); }
static inline __m128i spu_gbb(__m128i a){ return spu_pref((uint32_t)_mm_movemask_epi8(spu_backwards_(_mm_slli_epi16(a,7)))); }
static inline __m128i spu_fsm(uint32_t m){ __m128i bit=_mm_setr_epi32(8,4,2,1); return _mm_cmpeq_epi32(_mm_and_si128(_mm_set1_epi32((int)m),bit),bit); }
static inline __m128i spu_fsmh(uint32_t m){ __m128i bit=_mm_setr_epi16(64,128,16,32,4,8,1,2); return _mm_cmpeq_epi16(_mm_and_si128(_mm_set1_epi16((short)m),bit),bit); }
static inline __m128i spu_fsmb(uint32_t m){
    __m128i bit=_mm_setr_epi8(16,32,64,(char)128,1,2,4,8,16,32,64,(char)128,1,2,4,8);
    __m128i all=_mm_shuffle_epi8(_mm_cvtsi32_si128((int)m),_mm_setr_epi8(1,1,1,1,1,1,1,1,0,0,0,0,0,0,0,0));
    return _mm_cmpeq_epi8(_mm_and_si128(all,bit),bit);
}

#define SPU_THREE_ _mm_set1_epi8(3)
static inline __m128i spu_shlqby(__m128i a, uint32_t n){ return _mm_shuffle_epi8(a,_mm_xor_si128(_mm_add_epi8(SPU_BSWAP_MASK,_mm_set1_epi8((char)(n+0x70))),SPU_THREE_)); }
static inline __m128i spu_rotqby(__m128i a, uint32_t n){ return _mm_shuffle_epi8(a,_mm_xor_si128(_mm_and_si128(_mm_add_epi8(SPU_BSWAP_MASK,_mm_set1_epi8((char)n)),_mm_set1_epi8(15)),SPU_THREE_)); }
static inline __m128i spu_rotqmby(__m128i a, uint32_t n){ return _mm_shuffle_epi8(a,_mm_xor_si128(_mm_sub_epi8(SPU_BSWAP_MASK,_mm_set1_epi8((char)n)),SPU_THREE_)); }
static inline __m128i spu_carry_left_(__m128i a, __m128i next, uint32_t n){ return _mm_or_si128(_mm_sll_epi32(a,_mm_cvtsi32_si128((int)n)),_mm_srl_epi32(next,_mm_cvtsi32_si128((int)(32-n)))); }
static inline __m128i spu_shlqbi(__m128i a, uint32_t n){ return spu_carry_left_(a,_mm_srli_si128(a,4),n); }
static inline __m128i spu_rotqbi(__m128i a, uint32_t n){ return spu_carry_left_(a,_mm_shuffle_epi32(a,_MM_SHUFFLE(0,3,2,1)),n); }
static inline __m128i spu_rotqmbi(__m128i a, uint32_t n){ return _mm_or_si128(_mm_srl_epi32(a,_mm_cvtsi32_si128((int)n)),_mm_sll_epi32(_mm_slli_si128(a,4),_mm_cvtsi32_si128((int)(32-n)))); }
static inline __m128i spu_shufb(__m128i a, __m128i b, __m128i c){
    __m128i at=_mm_xor_si128(_mm_and_si128(c,_mm_set1_epi8(15)),SPU_THREE_);
    __m128i sel=_mm_blendv_epi8(_mm_shuffle_epi8(a,at),_mm_shuffle_epi8(b,at),_mm_slli_epi16(c,3));
    __m128i fixed=_mm_shuffle_epi8(_mm_setr_epi8(0,0,0,0,0,0,0,0,0,0,0,0,-1,-1,(char)0x80,(char)0x80),_mm_and_si128(_mm_srli_epi16(c,4),_mm_set1_epi8(15)));
    return _mm_blendv_epi8(sel,fixed,c);
}
static inline __m128i spu_cins(uint32_t ea, uint32_t sz){
    uint32_t p=(ea&15u)&~(sz-1), first=sz<=4 ? 4-sz : 0;
    __m128i d=_mm_sub_epi8(SPU_BSWAP_MASK,_mm_set1_epi8((char)p));
    __m128i in=_mm_cmpeq_epi8(_mm_min_epu8(d,_mm_set1_epi8((char)(sz-1))),d);
    return _mm_blendv_epi8(_mm_add_epi8(SPU_BSWAP_MASK,_mm_set1_epi8(0x10)),_mm_add_epi8(d,_mm_set1_epi8((char)first)),in);
}

static inline __m128i spu_fmag_(__m128i a){
    __m128i m=_mm_and_si128(a,_mm_set1_epi32(0x7fffffff));
    return _mm_and_si128(m,_mm_cmpgt_epi32(m,_mm_set1_epi32(0x007fffff)));
}
static inline __m128i spu_fkey_(__m128i a){ __m128i neg=_mm_srai_epi32(a,31); return _mm_sub_epi32(_mm_xor_si128(spu_fmag_(a),neg),neg); }
static inline __m128i spu_fceq(__m128i a, __m128i b){ return _mm_cmpeq_epi32(spu_fkey_(a),spu_fkey_(b)); }
static inline __m128i spu_fcgt(__m128i a, __m128i b){ return _mm_cmpgt_epi32(spu_fkey_(a),spu_fkey_(b)); }
static inline __m128i spu_fcmeq(__m128i a, __m128i b){ return _mm_cmpeq_epi32(spu_fmag_(a),spu_fmag_(b)); }
static inline __m128i spu_fcmgt(__m128i a, __m128i b){ return _mm_cmpgt_epi32(spu_fmag_(a),spu_fmag_(b)); }

#define SPU_FLOAT_MODE 0xe040u
static inline void spu_float_mode(void){ _mm_setcsr(_mm_getcsr()|SPU_FLOAT_MODE); }
static inline int spu_isnan_(__m128 v){ return __builtin_expect(_mm_movemask_ps(_mm_cmpunord_ps(v,v)),0); }
static inline __m128 spu_fmul(__m128 a, __m128 b){
    extern __m128 spu_fmul_wide(__m128 a, __m128 b);
    __m128 r=_mm_mul_ps(a,b);
    return spu_isnan_(r) ? spu_fmul_wide(a,b) : r;
}
static inline __m128 spu_fmadd(__m128 a, __m128 b, __m128 c){
    extern __m128 spu_fmadd_wide(__m128 a, __m128 b, __m128 c);
    __m128 r=_mm_fmadd_ps(a,b,c);
    return spu_isnan_(r) ? spu_fmadd_wide(a,b,c) : r;
}
static inline __m128 spu_fnmsub(__m128 a, __m128 b, __m128 c){
    extern __m128 spu_fnmsub_wide(__m128 a, __m128 b, __m128 c);
    __m128 r=_mm_fnmadd_ps(a,b,c);
    return spu_isnan_(r) ? spu_fnmsub_wide(a,b,c) : r;
}
static inline __m128 spu_fmsub(__m128 a, __m128 b, __m128 c){
    extern __m128 spu_fmsub_wide(__m128 a, __m128 b, __m128 c);
    __m128 r=_mm_fmsub_ps(a,b,c);
    return spu_isnan_(r) ? spu_fmsub_wide(a,b,c) : r;
}
static inline __m128i spu_frest(__m128i a){
    __m128i m=_mm_and_si128(a,_mm_set1_epi32(0x7fffffff)), sign=_mm_andnot_si128(_mm_set1_epi32(0x7fffffff),a);
    __m128i none=_mm_cmpgt_epi32(_mm_set1_epi32(0x00800000),m), huge=_mm_cmpgt_epi32(m,_mm_set1_epi32(0x7e7fffff));
    __m128i r=_mm_castps_si128(_mm_div_ps(_mm_set1_ps(1.0f),_mm_castsi128_ps(a)));
    r=_mm_blendv_epi8(r,_mm_or_si128(sign,_mm_set1_epi32(0x7f7fffff)),none);
    return _mm_blendv_epi8(r,sign,huge);
}
static inline __m128i spu_frsqest(__m128i a){
    __m128i m=_mm_and_si128(a,_mm_set1_epi32(0x7fffffff));
    __m128i none=_mm_cmpgt_epi32(_mm_set1_epi32(0x00800000),m), wide=_mm_cmpgt_epi32(m,_mm_set1_epi32(0x7f7fffff));
    __m128i r=_mm_castps_si128(_mm_div_ps(_mm_set1_ps(1.0f),_mm_sqrt_ps(_mm_castsi128_ps(_mm_blendv_epi8(m,_mm_set1_epi32(0x7f7fffff),wide)))));
    return _mm_blendv_epi8(r,_mm_set1_epi32(0x7f7fffff),none);
}
static inline __m128 spu_scale_(int e){ union { uint32_t u; float f; } k; k.u=(uint32_t)(e+127)<<23; return _mm_set1_ps(k.f); }
static inline __m128 spu_csflt(__m128i a, int e){ return _mm_mul_ps(_mm_mul_ps(_mm_cvtepi32_ps(a),spu_scale_(e/2)),spu_scale_(e-e/2)); }
static inline __m128 spu_cuflt(__m128i a, int e){
    __m128 v=_mm_fmadd_ps(_mm_cvtepi32_ps(_mm_srli_epi32(a,16)),_mm_set1_ps(65536.0f),_mm_cvtepi32_ps(_mm_and_si128(a,SPU_LOW16_)));
    return _mm_mul_ps(_mm_mul_ps(v,spu_scale_(e/2)),spu_scale_(e-e/2));
}
static inline __m128i spu_cflts(__m128i a, int e){
    __m128 v=_mm_mul_ps(_mm_mul_ps(_mm_castsi128_ps(a),spu_scale_(e/2)),spu_scale_(e-e/2));
    __m128i high=_mm_andnot_si128(_mm_srai_epi32(a,31),_mm_castps_si128(_mm_cmpnlt_ps(v,_mm_set1_ps(2147483648.0f))));
    return _mm_xor_si128(_mm_cvttps_epi32(v),high);
}
static inline __m128i spu_cfltu(__m128i a, int e){
    __m128 v=_mm_mul_ps(_mm_mul_ps(_mm_castsi128_ps(a),spu_scale_(e/2)),spu_scale_(e-e/2)), top=_mm_set1_ps(2147483648.0f);
    __m128i big=_mm_castps_si128(_mm_cmpnlt_ps(v,top)), over=_mm_castps_si128(_mm_cmpnlt_ps(v,_mm_set1_ps(4294967296.0f)));
    __m128i low=_mm_cvttps_epi32(v), high=_mm_xor_si128(_mm_cvttps_epi32(_mm_sub_ps(v,top)),_mm_set1_epi32((int)0x80000000u));
    __m128i r=_mm_or_si128(_mm_blendv_epi8(low,high,big),over);
    return _mm_andnot_si128(_mm_srai_epi32(a,31),r);
}
enum { SPU_DFA, SPU_DFS, SPU_DFM, SPU_DFMA, SPU_DFMS, SPU_DFNMS, SPU_DFNMA };
void spu_double(int op, SpuReg* t, const SpuReg* a, const SpuReg* b);
void spu_frds(SpuReg* t, const SpuReg* a);

uint32_t spu_rdch(SPUContext* c, uint32_t ch);
void     spu_wrch(SPUContext* c, uint32_t ch, uint32_t val);
uint32_t spu_rchcnt(SPUContext* c, uint32_t ch);
void     spu_stop(SPUContext* c, uint32_t code);
void     spu_unimpl(const char* mnem, uint32_t pc);

typedef struct SpuThread SpuThread;
typedef void (*SpuBodyFn)(SPUContext*);
typedef struct SpuBody {
    uint32_t entry;
    void (*fn)(SPUContext*);
    const uint32_t* range;
    const uint32_t* sig_at;
    const uint8_t*  sig;
} SpuBody;
extern const SpuBody g_spu_bodies[];
extern const unsigned g_spu_nbodies;
void spu_interp(SPUContext* c);
int spu_body_hit(uint32_t pc, const uint8_t* ls);
typedef struct { SpuBodyFn fn; const uint32_t* range; const uint8_t* sig; uint32_t ea, code_end; } SpuJob;
extern const SpuJob   g_spu_jobs[];
extern const unsigned g_spu_njobs;
void        spu_set_resolver(SpuBodyFn (*r)(uint32_t pc, const uint8_t* ls, int32_t* bias));
void        spu_set_intr_hook(int (*h)(SpuThread* t, uint32_t intr, uint32_t data1));
void        spu_rt_set_mainmem(uint8_t* base, uint64_t size);
void        spu_set_dma_read_hook(void (*h)(uint32_t ea, uint32_t sz),
                                  uint32_t lo, uint32_t hi);
void        spu_fifo_watch(uint32_t ea);
void        spu_fifo_watch_event(void* evt);
SpuThread*  spu_thread_create(void (*run)(SPUContext*), const uint8_t* image,
                              uint32_t img_lsaddr, uint32_t img_size, uint32_t entry);
void        spu_thread_join(SpuThread* t);
uint8_t*    spu_thread_ls(SpuThread* t);
SpuThread*  spu_thread_alloc(void);
void        spu_thread_write_ls(SpuThread* t, uint32_t lsaddr, const void* src, uint32_t n);
void        spu_thread_set_arg64(SpuThread* t, int reg, uint64_t v);
void        spu_thread_start_at(SpuThread* t, void (*run)(SPUContext*), uint32_t entry);
int         spu_thread_running(SpuThread* t);
uint32_t    spu_thread_stop_code(SpuThread* t);
uint32_t    spu_thread_pc(SpuThread* t);
void        spu_push_inmbox(SpuThread* t, uint32_t v);
int         spu_pop_outmbox(SpuThread* t, uint32_t* out);
void        spu_signal(SpuThread* t, int which, uint32_t v);
