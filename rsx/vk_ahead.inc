typedef struct {
    uint32_t fixed[17];
    uint32_t nva;
    VkVertexInputBindingDescription vb[16];
    VkVertexInputAttributeDescription va[16];
} PipeDesc;

typedef struct {
    uint64_t key, same, vs, fs;
    uint32_t used, tex_used, vtex_used, nconst;
    int32_t  scale, vr;
    PipeDesc desc;
} AheadPipe;

typedef struct { uint64_t magic, stamp; uint32_t vendor, device, driver, options; } AheadHead;
typedef struct { uint32_t kind, bytes; uint64_t sum; } AheadRec;
typedef struct { uint64_t hash; const uint32_t* words; uint32_t n; } AheadCode;

enum { AHEAD_CODE = 1, AHEAD_PIPE = 2, AHEAD_MAX = 8192, AHEAD_SLOTS = 32768, AHEAD_LIMIT = 256 << 20 };
#define AHEAD_MAGIC 0x3130444145484153ull
#define AHEAD_SEED  0x9e3779b97f4a7c15ull
#ifndef SHADER_STAMP
#define SHADER_STAMP __DATE__ __TIME__
#endif

static AheadPipe  g_ahead[AHEAD_MAX];
static VkPipeline volatile g_ahead_pipe[AHEAD_MAX];
static int        g_ahead_n;
static int        g_ahead_key[AHEAD_SLOTS], g_ahead_same[AHEAD_SLOTS];
static AheadCode  g_ahead_code[AHEAD_SLOTS];
static uint64_t   g_ahead_codes[AHEAD_SLOTS], g_ahead_keys[AHEAD_SLOTS];
static volatile LONG g_ahead_ready, g_ahead_next, g_ahead_made, g_ahead_left;
static int        g_ahead_on = -1;
static CRITICAL_SECTION g_ahead_lock;
static uint8_t*   g_ahead_buf;
static size_t     g_ahead_len, g_ahead_cap, g_ahead_size;
static char       g_ahead_path[MAX_PATH];

static VkResult pipe_make(const PipeDesc* d, VkShaderModule vm, VkShaderModule fm, VkPipeline* out){
    const uint32_t* f=d->fixed;
    VkPipelineShaderStageCreateInfo stg[2]={
        {.sType=VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO,
         .stage=VK_SHADER_STAGE_VERTEX_BIT,.module=vm,.pName="main"},
        {.sType=VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO,
         .stage=VK_SHADER_STAGE_FRAGMENT_BIT,.module=fm,.pName="main"}};
    VkPipelineVertexInputStateCreateInfo vin={.sType=VK_STRUCTURE_TYPE_PIPELINE_VERTEX_INPUT_STATE_CREATE_INFO,
        .vertexBindingDescriptionCount=d->nva,.pVertexBindingDescriptions=d->vb,
        .vertexAttributeDescriptionCount=d->nva,.pVertexAttributeDescriptions=d->va};
    VkPipelineInputAssemblyStateCreateInfo ia={.sType=VK_STRUCTURE_TYPE_PIPELINE_INPUT_ASSEMBLY_STATE_CREATE_INFO,
        .topology=(VkPrimitiveTopology)f[0],.primitiveRestartEnable=f[1]};
    VkPipelineViewportStateCreateInfo vpst={.sType=VK_STRUCTURE_TYPE_PIPELINE_VIEWPORT_STATE_CREATE_INFO,
        .viewportCount=1,.scissorCount=1};
    VkPipelineRasterizationStateCreateInfo rs={.sType=VK_STRUCTURE_TYPE_PIPELINE_RASTERIZATION_STATE_CREATE_INFO,
        .polygonMode=VK_POLYGON_MODE_FILL,.cullMode=f[2],.frontFace=(VkFrontFace)f[3],
        .depthBiasEnable=f[4],.lineWidth=1.0f};
    VkPipelineMultisampleStateCreateInfo ms={.sType=VK_STRUCTURE_TYPE_PIPELINE_MULTISAMPLE_STATE_CREATE_INFO,
        .rasterizationSamples=VK_SAMPLE_COUNT_1_BIT};
    VkPipelineDepthStencilStateCreateInfo ds={.sType=VK_STRUCTURE_TYPE_PIPELINE_DEPTH_STENCIL_STATE_CREATE_INFO,
        .depthTestEnable=f[5],.depthWriteEnable=f[6],.depthCompareOp=(VkCompareOp)f[7]};
    VkPipelineColorBlendAttachmentState ba={.blendEnable=f[8],
        .srcColorBlendFactor=(VkBlendFactor)f[9],.dstColorBlendFactor=(VkBlendFactor)f[10],.colorBlendOp=(VkBlendOp)f[11],
        .srcAlphaBlendFactor=(VkBlendFactor)f[12],.dstAlphaBlendFactor=(VkBlendFactor)f[13],.alphaBlendOp=(VkBlendOp)f[14],
        .colorWriteMask=f[15]};
    VkPipelineColorBlendStateCreateInfo cb={.sType=VK_STRUCTURE_TYPE_PIPELINE_COLOR_BLEND_STATE_CREATE_INFO,
        .attachmentCount=1,.pAttachments=&ba};
    VkDynamicState dyn[3]={VK_DYNAMIC_STATE_VIEWPORT,VK_DYNAMIC_STATE_SCISSOR,VK_DYNAMIC_STATE_DEPTH_BIAS};
    VkPipelineDynamicStateCreateInfo dst={.sType=VK_STRUCTURE_TYPE_PIPELINE_DYNAMIC_STATE_CREATE_INFO,
        .dynamicStateCount=f[4]?3:2,.pDynamicStates=dyn};
    VkGraphicsPipelineCreateInfo pci={.sType=VK_STRUCTURE_TYPE_GRAPHICS_PIPELINE_CREATE_INFO,
        .stageCount=2,.pStages=stg,.pVertexInputState=&vin,
        .pInputAssemblyState=&ia,.pViewportState=&vpst,
        .pRasterizationState=&rs,.pMultisampleState=&ms,
        .pDepthStencilState=&ds,.pColorBlendState=&cb,.pDynamicState=&dst,
        .layout=g_playout,.renderPass=g_pass[f[16]&1][f[16]>>1&1],.subpass=0};
    return vkCreateGraphicsPipelines(g_dev,pipe_cache(),1,&pci,NULL,out);
}

static uint32_t ahead_slot(uint64_t h){ return (uint32_t)(h^(h>>32))*2654435761u>>17; }
static int ahead_add(uint64_t* set, uint64_t h){
    uint32_t s=ahead_slot(h);
    for(int k=0;k<AHEAD_SLOTS;k++,s=(s+1)&(AHEAD_SLOTS-1)){
        if(set[s]==h) return 0;
        if(!set[s]){ set[s]=h; return 1; }
    }
    return 0;
}
static AheadCode* ahead_code(uint64_t h){
    uint32_t s=ahead_slot(h);
    for(int k=0;k<AHEAD_SLOTS;k++,s=(s+1)&(AHEAD_SLOTS-1))
        if(!g_ahead_code[s].hash||g_ahead_code[s].hash==h) return &g_ahead_code[s];
    return 0;
}
static int* ahead_index(int* table, uint64_t h, size_t field){
    uint32_t s=ahead_slot(h);
    for(int k=0;k<AHEAD_SLOTS;k++,s=(s+1)&(AHEAD_SLOTS-1))
        if(!table[s]||*(const uint64_t*)((const uint8_t*)&g_ahead[table[s]-1]+field)==h) return &table[s];
    return 0;
}
static const AheadPipe* ahead_find(uint64_t key){
    if(!g_ahead_ready) return 0;
    const int* at=ahead_index(g_ahead_key,key,offsetof(AheadPipe,key));
    return at&&*at?&g_ahead[*at-1]:0;
}
static VkPipeline ahead_same(uint64_t same){
    if(!g_ahead_ready) return VK_NULL_HANDLE;
    const int* at=ahead_index(g_ahead_same,same,offsetof(AheadPipe,same));
    return at&&*at?g_ahead_pipe[*at-1]:VK_NULL_HANDLE;
}

static uint32_t ahead_options(void){
    static const char* const names[]={"PS3_FP_NANKEEP","PS3_FP_NOCLAMP","PS3_FP_NOCOND","PS3_FP_NOFLRNUDGE",
        "PS3_FP_NOFP16","PS3_FP_NOSAT","PS3_FP_NOSCALE","PS3_FP_SHADOWBIAS","PS3_RSX_FPMIX","PS3_RSX_KILLVIS",
        "PS3_RSX_NOSHADOW","PS3_RSX_PIXTRACE","PS3_RSX_SHADOWVIS","PS3_RSX_VISATTR","PS3_RSX_VISFP","PS3_RSX_VISG",
        "PS3_RSX_VISREG","PS3_RSX_FLATFS","PS3_RSX_PASSVS","PS3_RSX_UVFS","PS3_RSX_TEXFS","PS3_RSX_FSFILE",
        "PS3_RSX_NODEPTH","PS3_RSX_NOBLEND","PS3_RSX_NOCULL","PS3_RSX_TXLHALF","PS3_RSX_PSIZEMAX"};
    uint64_t h=AHEAD_SEED;
    for(unsigned i=0;i<sizeof names/sizeof names[0];i++){
        const char* e=config_advanced(names[i]);
        h=fnv1a(&i,sizeof i,h);
        if(e) h=fnv1a(e,strlen(e)+1,h);
    }
    return (uint32_t)(h^(h>>32));
}
static AheadHead ahead_head(void){
    VkPhysicalDeviceProperties pp; vkGetPhysicalDeviceProperties(g_phys,&pp);
    AheadHead h={AHEAD_MAGIC,fnv1a(SHADER_STAMP,sizeof SHADER_STAMP,AHEAD_SEED),
                 pp.vendorID,pp.deviceID,pp.driverVersion,ahead_options()};
    h.stamp=fnv1a(&(uint32_t){sizeof(AheadPipe)},4,h.stamp);
    return h;
}

static void ahead_put(uint32_t kind, const void* a, size_t na, const void* b, size_t nb){
    size_t n=na+nb, all=(sizeof(AheadRec)+n+7)&~(size_t)7;
    if(g_ahead_size+g_ahead_len+all>AHEAD_LIMIT) return;
    if(g_ahead_len+all>g_ahead_cap){
        size_t cap=(g_ahead_len+all)*2;
        uint8_t* p=(uint8_t*)realloc(g_ahead_buf,cap);
        if(!p) return;
        g_ahead_buf=p; g_ahead_cap=cap;
    }
    uint8_t* at=g_ahead_buf+g_ahead_len;
    memset(at,0,all);
    memcpy(at+sizeof(AheadRec),a,na);
    if(nb) memcpy(at+sizeof(AheadRec)+na,b,nb);
    AheadRec r={kind,(uint32_t)n,fnv1a(at+sizeof(AheadRec),n,AHEAD_SEED+kind)};
    memcpy(at,&r,sizeof r);
    g_ahead_len+=all;
}
static uint64_t ahead_put_code(const uint32_t* words, uint32_t n){
    uint64_t h=hash_wide(words,(size_t)n*4,AHEAD_SEED)|1;
    if(ahead_add(g_ahead_codes,h)) ahead_put(AHEAD_CODE,&h,8,words,(size_t)n*4);
    return h;
}
static void ahead_note(AheadPipe* p, const uint32_t* vs, uint32_t nvs, const uint32_t* fs, uint32_t nfs){
    if(g_ahead_on<=0||!g_ahead_ready) return;
    EnterCriticalSection(&g_ahead_lock);
    if(ahead_add(g_ahead_keys,p->key|1)){
        p->scale=g_render_setting; p->vr=g_vr;
        p->vs=ahead_put_code(vs,nvs); p->fs=ahead_put_code(fs,nfs);
        ahead_put(AHEAD_PIPE,p,sizeof *p,0,0);
    }
    LeaveCriticalSection(&g_ahead_lock);
}
static void ahead_flush(void){
    if(g_ahead_on<=0||!g_ahead_ready) return;
    EnterCriticalSection(&g_ahead_lock);
    if(g_ahead_len){
        CreateDirectoryA("cache",NULL);
        FILE* f=fopen(g_ahead_path,g_ahead_size?"r+b":"wb");
        if(f){
            int ok=1;
            if(!g_ahead_size){
                AheadHead h=ahead_head();
                ok=fwrite(&h,sizeof h,1,f)==1;
                g_ahead_size=sizeof h;
            } else ok=!_fseeki64(f,(long long)g_ahead_size,SEEK_SET);
            if(ok&&fwrite(g_ahead_buf,1,g_ahead_len,f)==g_ahead_len&&!fflush(f)) g_ahead_size+=g_ahead_len;
            fclose(f);
            g_ahead_len=0;
        }
    }
    LeaveCriticalSection(&g_ahead_lock);
}

static int ahead_load(void){
    FILE* f=fopen(g_ahead_path,"rb");
    if(!f) return 0;
    _fseeki64(f,0,SEEK_END); long long n=_ftelli64(f); _fseeki64(f,0,SEEK_SET);
    AheadHead want=ahead_head(), head;
    uint8_t* d=n>(long long)sizeof head&&n<=AHEAD_LIMIT?(uint8_t*)malloc((size_t)n):0;
    if(!d||fread(d,1,(size_t)n,f)!=(size_t)n) n=0;
    fclose(f);
    if(n) memcpy(&head,d,sizeof head);
    if(!n||memcmp(&head,&want,sizeof head)){ free(d); return 0; }
    size_t at=sizeof head;
    while(at+sizeof(AheadRec)<=(size_t)n){
        AheadRec r; memcpy(&r,d+at,sizeof r);
        const uint8_t* body=d+at+sizeof r;
        if(r.bytes>(size_t)n-at-sizeof r||fnv1a(body,r.bytes,AHEAD_SEED+r.kind)!=r.sum) break;
        if(r.kind==AHEAD_CODE&&r.bytes>8){
            uint64_t h; memcpy(&h,body,8);
            AheadCode* c=ahead_code(h);
            if(c&&!c->hash){ c->hash=h; c->words=(const uint32_t*)(body+8); c->n=(r.bytes-8)/4; ahead_add(g_ahead_codes,h); }
        } else if(r.kind==AHEAD_PIPE&&r.bytes==sizeof(AheadPipe)&&g_ahead_n<AHEAD_MAX){
            AheadPipe* p=&g_ahead[g_ahead_n]; memcpy(p,body,sizeof *p);
            int* k=ahead_index(g_ahead_key,p->key,offsetof(AheadPipe,key));
            if(p->desc.nva<=16&&k&&!*k){
                *k=++g_ahead_n;
                int* m=ahead_index(g_ahead_same,p->same,offsetof(AheadPipe,same));
                if(m&&!*m) *m=g_ahead_n;
                ahead_add(g_ahead_keys,p->key|1);
            }
        }
        at+=(sizeof r+r.bytes+7)&~(size_t)7;
        g_ahead_size=at<(size_t)n?at:(size_t)n;
    }
    return g_ahead_n;
}
static DWORD WINAPI ahead_worker(LPVOID arg){
    (void)arg;
    ULONGLONG t0=GetTickCount64();
    for(;;){
        int i=(int)InterlockedIncrement(&g_ahead_next)-1;
        if(i>=g_ahead_n) break;
        const AheadPipe* p=&g_ahead[i];
        const int* owner=ahead_index(g_ahead_same,p->same,offsetof(AheadPipe,same));
        if(!owner||*owner!=i+1||p->scale!=g_render_setting||p->vr!=g_vr||((p->desc.fixed[16]&2)&&!g_vr)) continue;
        const AheadCode *v=ahead_code(p->vs), *q=ahead_code(p->fs);
        if(!v||!v->n||!q||!q->n) continue;
        VkShaderModule vm=make_module(v->words,(int)v->n), fm=make_module(q->words,(int)q->n);
        VkPipeline pipe=VK_NULL_HANDLE;
        if(vm&&fm&&pipe_make(&p->desc,vm,fm,&pipe)==VK_SUCCESS){
            InterlockedExchangePointer((void* volatile*)&g_ahead_pipe[i],(void*)pipe);
            InterlockedIncrement(&g_ahead_made);
        }
        if(vm) vkDestroyShaderModule(g_dev,vm,NULL);
        if(fm) vkDestroyShaderModule(g_dev,fm,NULL);
    }
    if(!InterlockedDecrement(&g_ahead_left))
        fprintf(stderr,"[RSXD] %ld of %d pipelines prepared in %llu ms\n",g_ahead_made,g_ahead_n,GetTickCount64()-t0);
    return 0;
}
static DWORD WINAPI ahead_loader(LPVOID arg){
    (void)arg;
    int n=ahead_load();
    MemoryBarrier();
    InterlockedExchange(&g_ahead_ready,1);
    if(!n) return 0;
    SYSTEM_INFO si; GetSystemInfo(&si);
    int count=si.dwNumberOfProcessors>=12?3:si.dwNumberOfProcessors>=6?2:1;
    InterlockedExchange(&g_ahead_left,count);
    for(int i=1;i<count;i++){
        HANDLE t=CreateThread(NULL,0,ahead_worker,NULL,CREATE_SUSPENDED,NULL);
        if(t){ SetThreadPriority(t,THREAD_PRIORITY_BELOW_NORMAL); ResumeThread(t); CloseHandle(t); }
        else InterlockedDecrement(&g_ahead_left);
    }
    return ahead_worker(NULL);
}
static void ahead_start(void){
    if(g_ahead_on>=0) return;
    const char* e=config_get("Video","PrepareShaders");
    g_ahead_on=e?atoi(e)!=0:1;
    if(!g_ahead_on) return;
    char exe[MAX_PATH]; DWORD n=GetModuleFileNameA(NULL,exe,sizeof exe);
    exe[n<sizeof exe?n:sizeof exe-1]=0;
    char* name=strrchr(exe,'\\'); name=name?name+1:exe;
    char* dot=strrchr(name,'.'); if(dot) *dot=0;
    snprintf(g_ahead_path,sizeof g_ahead_path,"cache\\%s_shaders.bin",name);
    InitializeCriticalSection(&g_ahead_lock);
    pipe_cache();
    HANDLE t=CreateThread(NULL,0,ahead_loader,NULL,CREATE_SUSPENDED,NULL);
    if(t){ SetThreadPriority(t,THREAD_PRIORITY_BELOW_NORMAL); ResumeThread(t); CloseHandle(t); }
    else g_ahead_on=0;
}
