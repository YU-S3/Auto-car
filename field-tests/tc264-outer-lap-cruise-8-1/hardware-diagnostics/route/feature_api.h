/* This immutable entry table lives in a separately verified 16 KiB sector. */
#define FEATURE_BASE 0xa011c000u
#define FEATURE_ABI 0x43565231u
struct RouteControl;
typedef struct {
    unsigned abi;
    int (*analyse)(const Pixel *,RouteView *,int edge_mode,int *icon,void (*service)(void),unsigned *icon_ticks);
    unsigned extension;
    int (*component)(const Pixel *,RouteView *,void (*service)(void));
    int (*recover)(const Pixel *,RouteView *,int,int,int,void (*service)(void));
    void (*shape)(int [2],const int [2],int,int,RouteView,int,int *);
    int (*pair)(const Pixel *,const Pixel *,RouteView *,void (*service)(void));
    void (*decide)(struct RouteControl *,RouteView,int,int,int,int,int,int,int,int);
} FeatureApi;
#define FEATURE_EXTENSION 0x47415037u
#define FEATURE_API ((const volatile FeatureApi *)FEATURE_BASE)
