#include "spu_lift.hpp"
#include "spu_decode.hpp"
#include <cstdarg>
#include <cstdio>
#include <cstring>
#include <vector>

static std::string F(const char* f, ...) {
    char b[1024]; va_list ap; va_start(ap, f); vsnprintf(b, sizeof b, f, ap); va_end(ap);
    return b;
}

static std::string RT(const SpuInsn& d){ return F("c->r[%u]", d.rt); }
static std::string RA(const SpuInsn& d){ return F("c->r[%u]", d.ra); }
static std::string RB(const SpuInsn& d){ return F("c->r[%u]", d.rb); }
static std::string RC(const SpuInsn& d){ return F("c->r[%u]", d.rc); }

struct Lift {
    uint32_t lo = 0, hi = 0;
    bool reloc = false, cold = false;
    bool inside(uint32_t a) const { return a >= lo && a < hi; }
    std::string at(uint32_t a) const { return reloc ? F("((0x%xu+_b)&0x3fffcu)", a) : F("0x%xu", a & 0x3fffc); }
    std::string leave() const { return cold ? "return 0;" : "return;"; }
    std::string jump(uint32_t a) const {
        if (inside(a)) return F("goto loc_%x;", a);
        return F("c->pc=%s; ", at(a).c_str()) + leave();
    }
    std::string jump_abs(uint32_t a) const {
        if (!reloc) return jump(a);
        return F("c->pc=0x%xu; goto dispatch;", a);
    }
};

static std::string set(const SpuInsn& d, const std::string& e){ return RT(d) + ".v=" + e + ";\n"; }
static std::string setf(const SpuInsn& d, const std::string& e){ return RT(d) + ".f=" + e + ";\n"; }

struct Simple { const char* mnem; const char* form; };
static const Simple g_simple[] = {
    {"a","_mm_add_epi32(A,B)"}, {"ai","_mm_add_epi32(A,I32)"}, {"ah","_mm_add_epi16(A,B)"}, {"ahi","_mm_add_epi16(A,I16)"},
    {"sf","_mm_sub_epi32(B,A)"}, {"sfi","_mm_sub_epi32(I32,A)"}, {"sfh","_mm_sub_epi16(B,A)"}, {"sfhi","_mm_sub_epi16(I16,A)"},
    {"addx","_mm_add_epi32(_mm_add_epi32(A,B),_mm_and_si128(T,_mm_set1_epi32(1)))"},
    {"sfx","_mm_add_epi32(_mm_add_epi32(B,spu_not(A)),_mm_and_si128(T,_mm_set1_epi32(1)))"},
    {"cg","spu_cg(A,B)"}, {"bg","spu_bg(A,B)"},
    {"mpy","spu_mpy(A,B)"}, {"mpyi","spu_mpy(A,I32)"}, {"mpyu","spu_mpyu(A,B)"}, {"mpyui","spu_mpyu(A,_mm_and_si128(I32,SPU_LOW16_))"},
    {"mpyh","spu_mpyh(A,B)"}, {"mpyhh","spu_mpyhh(A,B)"}, {"mpyhhu","spu_mpyhhu(A,B)"}, {"mpys","_mm_srai_epi32(spu_mpy(A,B),16)"},
    {"mpya","_mm_add_epi32(spu_mpy(A,B),C)"}, {"mpyhha","_mm_add_epi32(T,spu_mpyhh(A,B))"}, {"mpyhhau","_mm_add_epi32(T,spu_mpyhhu(A,B))"},
    {"and","_mm_and_si128(A,B)"}, {"or","_mm_or_si128(A,B)"}, {"xor","_mm_xor_si128(A,B)"},
    {"nand","spu_not(_mm_and_si128(A,B))"}, {"nor","spu_not(_mm_or_si128(A,B))"}, {"eqv","spu_not(_mm_xor_si128(A,B))"},
    {"andc","_mm_andnot_si128(B,A)"}, {"orc","_mm_or_si128(A,spu_not(B))"},
    {"andi","_mm_and_si128(A,I32)"}, {"xori","_mm_xor_si128(A,I32)"},
    {"andbi","_mm_and_si128(A,I8)"}, {"orbi","_mm_or_si128(A,I8)"}, {"xorbi","_mm_xor_si128(A,I8)"},
    {"andhi","_mm_and_si128(A,I16)"}, {"orhi","_mm_or_si128(A,I16)"}, {"xorhi","_mm_xor_si128(A,I16)"},
    {"ceq","_mm_cmpeq_epi32(A,B)"}, {"ceqi","_mm_cmpeq_epi32(A,I32)"}, {"ceqh","_mm_cmpeq_epi16(A,B)"}, {"ceqhi","_mm_cmpeq_epi16(A,I16)"},
    {"ceqb","_mm_cmpeq_epi8(A,B)"}, {"ceqbi","_mm_cmpeq_epi8(A,I8)"},
    {"cgt","_mm_cmpgt_epi32(A,B)"}, {"cgti","_mm_cmpgt_epi32(A,I32)"}, {"cgth","_mm_cmpgt_epi16(A,B)"}, {"cgthi","_mm_cmpgt_epi16(A,I16)"},
    {"cgtb","_mm_cmpgt_epi8(A,B)"}, {"cgtbi","_mm_cmpgt_epi8(A,I8)"},
    {"clgt","spu_above_u32(A,B)"}, {"clgti","spu_above_u32(A,I32)"}, {"clgth","spu_above_u16(A,B)"}, {"clgthi","spu_above_u16(A,I16)"},
    {"clgtb","spu_above_u8(A,B)"}, {"clgtbi","spu_above_u8(A,I8)"},
    {"shl","spu_shl(A,B)"}, {"rot","spu_rot(A,B)"}, {"rotm","spu_rotm(A,B)"}, {"rotma","spu_rotma(A,B)"},
    {"xsbh","_mm_srai_epi16(_mm_slli_epi16(A,8),8)"}, {"xshw","_mm_srai_epi32(_mm_slli_epi32(A,16),16)"}, {"xswd","spu_xswd(A)"},
    {"cntb","spu_cntb(A)"}, {"avgb","_mm_avg_epu8(A,B)"}, {"absdb","spu_absdb(A,B)"}, {"sumb","spu_sumb(A,B)"},
    {"selb","spu_selb(A,B,C)"}, {"shufb","spu_shufb(A,B,C)"}, {"orx","spu_orx(A)"},
    {"gb","spu_gb(A)"}, {"gbh","spu_gbh(A)"}, {"gbb","spu_gbb(A)"}, {"fsm","spu_fsm(PA)"}, {"fsmh","spu_fsmh(PA)"}, {"fsmb","spu_fsmb(PA)"},
    {"shlqby","spu_shlqby(A,PB&31)"}, {"rotqby","spu_rotqby(A,PB&15)"}, {"rotqmby","spu_rotqmby(A,(0-PB)&31)"},
    {"shlqbi","spu_shlqbi(A,PB&7)"}, {"rotqbi","spu_rotqbi(A,PB&7)"}, {"rotqmbi","spu_rotqmbi(A,(0-PB)&7)"},
    {"rotqbybi","spu_rotqby(A,(PB>>3)&15)"}, {"rotqmbybi","spu_rotqmby(A,(0-(PB>>3))&31)"}, {"shlqbybi","spu_shlqby(A,(PB>>3)&31)"},
    {"fceq","spu_fceq(A,B)"}, {"fcgt","spu_fcgt(A,B)"}, {"fcmeq","spu_fcmeq(A,B)"}, {"fcmgt","spu_fcmgt(A,B)"},
    {"frest","spu_frest(A)"}, {"frsqest","spu_frsqest(A)"}, {"fi","B"}, {"fscrrd","_mm_setzero_si128()"},
};

static std::string expand(const char* form, const SpuInsn& d){
    std::string o;
    auto word=[&](const char* p, const char* w){ return strncmp(p,w,strlen(w))==0 && !isalnum((unsigned char)p[strlen(w)]) && p[strlen(w)]!='_'; };
    for (const char* p=form; *p; ){
        bool start = p==form || !(isalnum((unsigned char)p[-1]) || p[-1]=='_');
        if (start && word(p,"A")){ o+=RA(d)+".v"; p+=1; }
        else if (start && word(p,"B")){ o+=RB(d)+".v"; p+=1; }
        else if (start && word(p,"C")){ o+=RC(d)+".v"; p+=1; }
        else if (start && word(p,"T")){ o+=RT(d)+".v"; p+=1; }
        else if (start && word(p,"PA")){ o+=RA(d)+".w[0]"; p+=2; }
        else if (start && word(p,"PB")){ o+=RB(d)+".w[0]"; p+=2; }
        else if (start && word(p,"I32")){ o+=F("_mm_set1_epi32(%d)",d.imm); p+=3; }
        else if (start && word(p,"I16")){ o+=F("_mm_set1_epi16(%d)",(int)(int16_t)d.imm); p+=3; }
        else if (start && word(p,"I8")){ o+=F("_mm_set1_epi8(%d)",(int)(int8_t)d.imm); p+=2; }
        else o+=*p++;
    }
    return o;
}

static void lift_one(std::string& o, const SpuInsn& d, uint32_t pc, const Lift& L, bool wait){
    if(!d.mnem){ o += F("spu_unimpl(\"?\",0x%x);\n", pc); return; }
    const char* m = d.mnem;
    auto is=[&](const char* s){ return strcmp(m,s)==0; };
    int32_t imm = d.imm;
    uint32_t next = pc+4;
    uint32_t rel = (pc+((uint32_t)imm<<2))&0x3fffc, abs = ((uint32_t)imm<<2)&0x3fffc;

    for(const Simple& s : g_simple) if(is(s.mnem)){ o+=set(d,expand(s.form,d)); return; }

    if(is("il"))   { o+=set(d,F("_mm_set1_epi32(%d)",imm)); return; }
    if(is("ilh"))  { o+=set(d,F("_mm_set1_epi16(%d)",(int)(int16_t)imm)); return; }
    if(is("ilhu")) { o+=set(d,F("_mm_set1_epi32((int)0x%xu)",(uint32_t)(imm&0xffff)<<16)); return; }
    if(is("ila"))  { o+=set(d,F("_mm_set1_epi32(0x%x)",(uint32_t)imm&0x3ffff)); return; }
    if(is("iohl")) { o+=set(d,F("_mm_or_si128(%s.v,_mm_set1_epi32(0x%x))",RT(d).c_str(),imm&0xffff)); return; }
    if(is("ori"))  { o+=set(d,imm ? F("_mm_or_si128(%s.v,_mm_set1_epi32(%d))",RA(d).c_str(),imm) : RA(d)+".v"); return; }
    if(is("fsmbi")){ uint32_t w[4];
        for(int j=0;j<4;j++){ w[j]=0; for(int b=0;b<4;b++) if(((uint32_t)imm>>(15-(4*j+b)))&1) w[j]|=0xffu<<(24-8*b); }
        o+=set(d,F("_mm_setr_epi32((int)0x%xu,(int)0x%xu,(int)0x%xu,(int)0x%xu)",w[0],w[1],w[2],w[3])); return; }

    uint32_t back=(0u-(uint32_t)imm);
    if(is("shli"))  { o+=set(d,F("_mm_slli_epi32(%s.v,%u)",RA(d).c_str(),imm&0x3f)); return; }
    if(is("roti"))  { uint32_t n=imm&31; o+=set(d,F("_mm_or_si128(_mm_slli_epi32(%s.v,%u),_mm_srli_epi32(%s.v,%u))",RA(d).c_str(),n,RA(d).c_str(),32-n)); return; }
    if(is("rotmi")) { o+=set(d,F("_mm_srli_epi32(%s.v,%u)",RA(d).c_str(),back&0x3f)); return; }
    if(is("rotmai")){ o+=set(d,F("_mm_srai_epi32(%s.v,%u)",RA(d).c_str(),back&0x3f)); return; }
    if(is("shlhi")) { o+=set(d,F("_mm_slli_epi16(%s.v,%u)",RA(d).c_str(),imm&0x1f)); return; }
    if(is("rothi")) { uint32_t n=imm&15; o+=set(d,F("_mm_or_si128(_mm_slli_epi16(%s.v,%u),_mm_srli_epi16(%s.v,%u))",RA(d).c_str(),n,RA(d).c_str(),16-n)); return; }
    if(is("rothmi")){ o+=set(d,F("_mm_srli_epi16(%s.v,%u)",RA(d).c_str(),back&0x1f)); return; }
    if(is("rotmahi")){ o+=set(d,F("_mm_srai_epi16(%s.v,%u)",RA(d).c_str(),back&0x1f)); return; }
    if(is("shlqbyi")) { o+=set(d,F("spu_shlqby(%s.v,%u)",RA(d).c_str(),imm&0x1f)); return; }
    if(is("rotqbyi")) { o+=set(d,F("spu_rotqby(%s.v,%u)",RA(d).c_str(),imm&0xf)); return; }
    if(is("rotqmbyi")){ o+=set(d,F("spu_rotqmby(%s.v,%u)",RA(d).c_str(),back&0x1f)); return; }
    if(is("shlqbii")) { o+=set(d,F("spu_shlqbi(%s.v,%u)",RA(d).c_str(),imm&7)); return; }
    if(is("rotqbii")) { o+=set(d,F("spu_rotqbi(%s.v,%u)",RA(d).c_str(),imm&7)); return; }
    if(is("rotqmbii")){ o+=set(d,F("spu_rotqmbi(%s.v,%u)",RA(d).c_str(),back&7)); return; }

    if(is("shlh"))  { o+=F("SPU_LANES8(uint32_t s=%s.h[i]&0x1f; %s.h[i]=(uint16_t)(s<16?%s.h[i]<<s:0););\n",RB(d).c_str(),RT(d).c_str(),RA(d).c_str()); return; }
    if(is("roth"))  { o+=F("SPU_LANES8(uint32_t s=%s.h[i]&15; %s.h[i]=(uint16_t)((%s.h[i]<<s)|(%s.h[i]>>((16-s)&15))););\n",RB(d).c_str(),RT(d).c_str(),RA(d).c_str(),RA(d).c_str()); return; }
    if(is("rothm")) { o+=F("SPU_LANES8(uint32_t s=(0u-%s.h[i])&0x1f; %s.h[i]=(uint16_t)(s<16?%s.h[i]>>s:0););\n",RB(d).c_str(),RT(d).c_str(),RA(d).c_str()); return; }
    if(is("rotmah")){ o+=F("SPU_LANES8(uint32_t s=(0u-%s.h[i])&0x1f; %s.h[i]=(uint16_t)((int16_t)%s.h[i]>>(s<16?s:15)););\n",RB(d).c_str(),RT(d).c_str(),RA(d).c_str()); return; }
    if(is("clz"))   { o+=F("SPU_LANES4(%s.w[i]=%s.w[i]?(uint32_t)__builtin_clz(%s.w[i]):32u;);\n",RT(d).c_str(),RA(d).c_str(),RA(d).c_str()); return; }
    if(is("cgx"))   { o+=F("SPU_LANES4(%s.w[i]=(uint32_t)(((uint64_t)%s.w[i]+%s.w[i]+(%s.w[i]&1))>>32););\n",RT(d).c_str(),RA(d).c_str(),RB(d).c_str(),RT(d).c_str()); return; }
    if(is("bgx"))   { o+=F("SPU_LANES4(%s.w[i]=(uint32_t)(((uint64_t)%s.w[i]+(uint32_t)~%s.w[i]+(%s.w[i]&1))>>32););\n",RT(d).c_str(),RB(d).c_str(),RA(d).c_str(),RT(d).c_str()); return; }

    static const struct { const char* m; int size; bool x; } ins[]={ {"cbd",1,false},{"chd",2,false},{"cwd",4,false},{"cdd",8,false},{"cbx",1,true},{"chx",2,true},{"cwx",4,true},{"cdx",8,true} };
    for(auto& k : ins) if(is(k.m)){
        o+=set(d, k.x ? F("spu_cins(%s.w[0]+%s.w[0],%d)",RA(d).c_str(),RB(d).c_str(),k.size) : F("spu_cins(%s.w[0]+%d,%d)",RA(d).c_str(),imm,k.size)); return; }

    std::string ea;
    if(is("lqd")||is("stqd")) ea=F("%s.w[0]+(%d)",RA(d).c_str(),imm*16);
    else if(is("lqx")||is("stqx")) ea=F("%s.w[0]+%s.w[0]",RA(d).c_str(),RB(d).c_str());
    else if(is("lqa")||is("stqa")) ea=F("0x%xu",abs);
    else if(is("lqr")||is("stqr")) ea=L.at(rel);
    if(!ea.empty()){ o+=F("%s(c,%s,&%s);\n",m[0]=='s'?"spu_stq":wait?"spu_lq_wait":"spu_lq",ea.c_str(),RT(d).c_str()); return; }

    if(is("fa"))  { o+=setf(d,F("_mm_add_ps(%s.f,%s.f)",RA(d).c_str(),RB(d).c_str())); return; }
    if(is("fs"))  { o+=setf(d,F("_mm_sub_ps(%s.f,%s.f)",RA(d).c_str(),RB(d).c_str())); return; }
    if(is("fm"))  { o+=setf(d,F("spu_fmul(%s.f,%s.f)",RA(d).c_str(),RB(d).c_str())); return; }
    if(is("fma")) { o+=setf(d,F("spu_fmadd(%s.f,%s.f,%s.f)",RA(d).c_str(),RB(d).c_str(),RC(d).c_str())); return; }
    if(is("fnms")){ o+=setf(d,F("spu_fnmsub(%s.f,%s.f,%s.f)",RA(d).c_str(),RB(d).c_str(),RC(d).c_str())); return; }
    if(is("fms")) { o+=setf(d,F("spu_fmsub(%s.f,%s.f,%s.f)",RA(d).c_str(),RB(d).c_str(),RC(d).c_str())); return; }
    if(is("csflt")){ o+=setf(d,F("spu_csflt(%s.v,%d)",RA(d).c_str(),imm-155)); return; }
    if(is("cuflt")){ o+=setf(d,F("spu_cuflt(%s.v,%d)",RA(d).c_str(),imm-155)); return; }
    if(is("cflts")){ o+=set(d,F("spu_cflts(%s.v,%d)",RA(d).c_str(),173-imm)); return; }
    if(is("cfltu")){ o+=set(d,F("spu_cfltu(%s.v,%d)",RA(d).c_str(),173-imm)); return; }

    static const struct { const char* m; const char* op; } dbl[]={ {"dfa","SPU_DFA"},{"dfs","SPU_DFS"},{"dfm","SPU_DFM"},{"dfma","SPU_DFMA"},{"dfms","SPU_DFMS"},{"dfnms","SPU_DFNMS"},{"dfnma","SPU_DFNMA"} };
    for(auto& k : dbl) if(is(k.m)){ o+=F("spu_double(%s,&%s,&%s,&%s);\n",k.op,RT(d).c_str(),RA(d).c_str(),RB(d).c_str()); return; }
    if(is("dfceq")) { o+=F("for(int j=0;j<2;j++) spu_setd64(&%s,j,(spu_getdf(&%s,j)==spu_getdf(&%s,j))?~0ull:0ull);\n",RT(d).c_str(),RA(d).c_str(),RB(d).c_str()); return; }
    if(is("dfcgt")) { o+=F("for(int j=0;j<2;j++) spu_setd64(&%s,j,(spu_getdf(&%s,j)>spu_getdf(&%s,j))?~0ull:0ull);\n",RT(d).c_str(),RA(d).c_str(),RB(d).c_str()); return; }
    if(is("dfcmeq")){ o+=F("for(int j=0;j<2;j++) spu_setd64(&%s,j,(__builtin_fabs(spu_getdf(&%s,j))==__builtin_fabs(spu_getdf(&%s,j)))?~0ull:0ull);\n",RT(d).c_str(),RA(d).c_str(),RB(d).c_str()); return; }
    if(is("dfcmgt")){ o+=F("for(int j=0;j<2;j++) spu_setd64(&%s,j,(__builtin_fabs(spu_getdf(&%s,j))>__builtin_fabs(spu_getdf(&%s,j)))?~0ull:0ull);\n",RT(d).c_str(),RA(d).c_str(),RB(d).c_str()); return; }
    if(is("dftsv")) { o+=F("{ int m=%d; for(int j=0;j<2;j++){ uint64_t u=spu_getd64(&%s,j); int e=(int)((u>>52)&0x7ff); uint64_t fr=u&0xfffffffffffffull; int ng=(int)(u>>63); uint64_t r=0;"
        " if((m&0x40)&&e==0x7ff&&fr) r=~0ull; if((m&0x20)&&e==0x7ff&&!fr&&!ng) r=~0ull; if((m&0x10)&&e==0x7ff&&!fr&&ng) r=~0ull;"
        " if((m&0x08)&&!e&&!fr&&!ng) r=~0ull; if((m&0x04)&&!e&&!fr&&ng) r=~0ull; if((m&0x02)&&!e&&fr&&!ng) r=~0ull; if((m&0x01)&&!e&&fr&&ng) r=~0ull;"
        " spu_setd64(&%s,j,r); } }\n", imm&0x7f, RA(d).c_str(), RT(d).c_str()); return; }
    if(is("fesd")) { o+=F("{ double d0=(double)%s.fp[0], d1=(double)%s.fp[2]; spu_setdf(&%s,0,d0); spu_setdf(&%s,1,d1); }\n",RA(d).c_str(),RA(d).c_str(),RT(d).c_str(),RT(d).c_str()); return; }
    if(is("frds")) { o+=F("spu_frds(&%s,&%s);\n",RT(d).c_str(),RA(d).c_str()); return; }

    if(is("rdch"))  { o+=set(d,F("spu_pref(spu_rdch(c,%u))",d.ra)); return; }
    if(is("rchcnt")){ o+=set(d,F("spu_pref(spu_rchcnt(c,%u))",d.ra)); return; }
    if(is("wrch"))  { o+=F("spu_wrch(c,%u,%s.w[0]);\n",d.ra,RT(d).c_str()); return; }

    std::string link=RT(d)+".v=spu_pref("+L.at(next)+"); ";
    std::string away=F("c->pc=%s.w[0]&0x3fffc; goto dispatch;",RA(d).c_str());
    if(is("br"))   { o+=L.jump(rel)+"\n"; return; }
    if(is("bra"))  { o+=L.jump_abs(abs)+"\n"; return; }
    if(is("brsl")) { o+=link+L.jump(rel)+"\n"; return; }
    if(is("brasl")){ o+=link+L.jump_abs(abs)+"\n"; return; }
    if(is("bi"))   { o+=away+"\n"; return; }
    if(is("bisl")) { o+=F("c->pc=%s.w[0]&0x3fffc; ",RA(d).c_str())+link+"goto dispatch;\n"; return; }
    if(is("iret")) { o+="c->pc=c->srr0&0x3fffc; goto dispatch;\n"; return; }
    static const struct { const char* b; const char* bi; const char* test; } cond[]={
        {"brz","biz",".w[0]==0"},{"brnz","binz",".w[0]!=0"},{"brhz","bihz",".h[0]==0"},{"brhnz","bihnz",".h[0]!=0"} };
    for(auto& k : cond){
        if(is(k.b)) { o+=F("if(%s%s){ %s }\n",RT(d).c_str(),k.test,L.jump(rel).c_str()); return; }
        if(is(k.bi)){ o+=F("if(%s%s){ %s }\n",RT(d).c_str(),k.test,away.c_str()); return; }
    }

    if(is("hbr")||is("hbra")||is("hbrr")||is("hbrp")) { o+="/* branch hint */\n"; return; }
    if(is("heq")||is("heqi")||is("hgt")||is("hgti")||is("hlgt")||is("hlgti")) { o+="/* halt-if (assert) */\n"; return; }
    if(is("nop")||is("lnop")) { o+="/* nop */\n"; return; }
    if(is("sync")||is("dsync")) { o+="__atomic_signal_fence(__ATOMIC_SEQ_CST);\n"; return; }
    if(is("fscrwr")) { o+="/* fscrwr */\n"; return; }
    if(is("stop")||is("stopd")) { o+=F("spu_stop(c,0x%x); ",d.raw&0x3fff)+L.leave()+"\n"; return; }
    if(is("bisled")){ o+=link+"/* external event: never taken */\n"; return; }
    if(is("mfspr")) { o+=set(d,d.ra ? "spu_pref(0)" : "spu_pref(c->srr0)"); return; }
    if(is("mtspr")) { o+=d.ra ? std::string("/* mtspr */\n") : F("c->srr0=%s.w[0];\n",RT(d).c_str()); return; }

    o+=F("spu_unimpl(\"%s\",0x%x);\n", m, pc);
}

struct Flow { bool link=false, ends=false, stops=false, direct=false, channel=false; uint32_t target=0; };

static Flow flow(const SpuInsn& d, uint32_t pc){
    Flow f; if(!d.mnem) return f;
    auto is=[&](const char* s){ return strcmp(d.mnem,s)==0; };
    uint32_t rel=(pc+((uint32_t)d.imm<<2))&0x3fffc, abs=((uint32_t)d.imm<<2)&0x3fffc;
    if(is("br")||is("bra")){ f.ends=f.direct=true; f.target=is("br")?rel:abs; }
    else if(is("brsl")||is("brasl")){ f.link=f.direct=true; f.target=is("brsl")?rel:abs; }
    else if(is("brz")||is("brnz")||is("brhz")||is("brhnz")){ f.direct=true; f.target=rel; }
    else if(is("bi")||is("iret")) f.ends=true;
    else if(is("bisl")||is("bisled")) f.link=true;
    else if(is("stop")||is("stopd")){ f.stops=f.channel=true; }
    else if(is("rdch")||is("wrch")||is("rchcnt")||is("sync")||is("dsync")) f.channel=true;
    return f;
}

static std::vector<uint8_t> find_waits(const std::vector<SpuInsn>& in, const std::vector<Flow>& fl, uint32_t base){
    uint32_t n=(uint32_t)in.size();
    std::vector<uint8_t> wait(n,0);
    auto starts=[&](uint32_t k, const char* s){ return in[k].mnem && strncmp(in[k].mnem,s,strlen(s))==0; };
    auto constant=[&](uint32_t k){ return starts(k,"il") || starts(k,"iohl") || starts(k,"fsmbi"); };
    auto writes=[&](uint32_t k){ return in[k].mnem && !starts(k,"stq") && !starts(k,"br") && !starts(k,"bi") && !starts(k,"hb") && !starts(k,"nop") &&
                                        !starts(k,"lnop") && !starts(k,"wrch") && !starts(k,"stop") && !starts(k,"heq") && !starts(k,"hgt") && !starts(k,"hlgt"); };
    for(uint32_t end=0; end<n; end++){
        if(!fl[end].direct || fl[end].link || fl[end].target<base) continue;
        uint32_t top=(fl[end].target-base)/4;
        if(top>end) continue;
        bool open=true, any=false;
        for(uint32_t k=top;k<=end && open;k++){ if(fl[k].channel) open=false; if(starts(k,"lq")) any=true; }
        if(!open || !any) continue;
        bool moves[128]={false};
        for(bool more=true; more; ){
            more=false;
            for(uint32_t k=top;k<=end;k++){
                if(!writes(k) || constant(k) || moves[in[k].rt]) continue;
                const SpuInsn& d=in[k];
                bool uses_b = d.fmt==RR || d.fmt==RRR;
                if(starts(k,"lq") || d.ra==d.rt || (uses_b && d.rb==d.rt) || moves[d.ra] || (uses_b && moves[d.rb]) || (d.fmt==RRR && moves[d.rc])){ moves[d.rt]=true; more=true; }
            }
        }
        for(uint32_t k=top;k<=end;k++){
            if(!starts(k,"lq")) continue;
            bool m=(starts(k,"lqd") && moves[in[k].ra]) || (starts(k,"lqx") && (moves[in[k].ra] || moves[in[k].rb]));
            if(!m) wait[k]=1;
        }
    }
    return wait;
}

std::string spu_lift_image(const uint8_t* code, uint32_t base, uint32_t size, uint32_t entry,
                           const char* fname, bool reloc){
    uint32_t n=size>>2, end=base+(size&~3u);
    std::vector<SpuInsn> in(n); std::vector<Flow> fl(n); std::vector<uint32_t> raw(n);
    for(uint32_t k=0;k<n;k++){
        const uint8_t* p=code+4*k;
        raw[k]=((uint32_t)p[0]<<24)|((uint32_t)p[1]<<16)|((uint32_t)p[2]<<8)|p[3];
        in[k]=spu_decode(raw[k]); fl[k]=flow(in[k],base+4*k);
    }
    std::vector<uint8_t> way_in(n,0), wait=find_waits(in,fl,base);
    auto enter=[&](uint32_t a){ if(a>=base && a<end && !(a&3) && in[(a-base)/4].mnem) way_in[(a-base)/4]=1; };
    enter(base); enter(entry);
    for(uint32_t k=0;k<n;k++){
        uint32_t a=base+4*k;
        if(fl[k].link || fl[k].ends) enter(a+4);
        if(fl[k].ends){
            uint32_t j=k+1;
            while(j<n && in[j].mnem && (!strcmp(in[j].mnem,"nop") || !strcmp(in[j].mnem,"lnop"))) j++;
            enter(base+4*j);
        }
        if(in[k].mnem && !strcmp(in[k].mnem,"ila")) enter((uint32_t)in[k].imm&0x3ffff);
        enter(raw[k]);
    }

    auto lift=[&](bool cold){
        Lift L; L.lo=base; L.hi=end; L.reloc=reloc; L.cold=cold;
        std::string body;
        for(uint32_t k=0;k<n;k++){
            uint32_t pc=base+4*k;
            body+=F("loc_%x: ",pc);
            if(cold && way_in[k]){ body+=F("c->pc=%s; return 1;\n",L.at(pc).c_str()); continue; }
            lift_one(body,in[k],pc,L,wait[k]);
        }
        return body+F("    c->pc=%s; ",L.at(end).c_str())+L.leave()+"\n}\n";
    };
    auto table=[&](bool cold){
        std::string t=F("    static const void* const labtab[%u] = {\n",n ? n : 1u); int col=0;
        for(uint32_t k=0;k<n;k++) if((way_in[k]!=0)!=cold){ t+=F("[%u]=&&loc_%x,",k,base+4*k); if(++col==12){ t+="\n"; col=0; } }
        return t+"\n    };\n";
    };
    std::string bias=reloc ? "    const uint32_t _b=(uint32_t)c->pc_bias;\n" : "";
    std::string index=F("uint32_t _i=(c->pc-0x%xu%s)>>2; if(_i>=%uu)",base,reloc?"-_b":"",n);

    std::string out="#include \"spu_runtime.h\"\n#include <math.h>\n\n";
    out+=F("__attribute__((cold,noinline,optnone)) static int %s_any(SPUContext* c){\n    SPU_ENTER(c);\n",fname)+table(true)+bias;
    out+="dispatch: { "+index+" return 0; if(!labtab[_i]) return 1; goto *labtab[_i]; }\n"+lift(true)+"\n";
    out+=F("void %s(SPUContext* c){\n    SPU_ENTER(c);\n",fname)+table(false)+bias;
    out+=F("    if(!c->pc) c->pc=%s;\n",Lift{base,end,reloc,false}.at(entry).c_str());
    out+="dispatch: { "+index+F(" return; if(__builtin_expect(!labtab[_i],0)){ if(!%s_any(c)) return; goto dispatch; } goto *labtab[_i]; }\n",fname)+lift(false);
    out+=F("const uint32_t %s_range[2] = {0x%x, 0x%x};\n",fname,base,end);
    uint32_t soff=(entry>=base && entry-base+16<=size) ? entry-base : 0;
    out+=F("const uint32_t %s_sigat = 0x%x;\n",fname,base+soff);
    out+=F("const uint8_t %s_sig[16] = {",fname);
    for(int k=0;k<16;k++) out+=F("%s0x%02x",k?",":"",soff+(uint32_t)k<size?code[soff+k]:0);
    out+="};\n";
    return out;
}
