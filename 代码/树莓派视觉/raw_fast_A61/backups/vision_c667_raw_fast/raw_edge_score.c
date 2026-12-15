/* Optional scalar kernel for existing 72-direction rim scoring. No hardware IO. */
#include <math.h>
#include <stddef.h>
#ifdef _WIN32
#define API __declspec(dllexport)
#else
#define API __attribute__((visibility("default")))
#endif

static float select_k(float *v,int n,int k) {
  int lo=0,hi=n-1;
  while(lo<hi) {
    float pivot=v[(lo+hi)/2];int i=lo,j=hi;
    while(i<=j) {
      while(v[i]<pivot)++i;
      while(v[j]>pivot)--j;
      if(i<=j) { float t=v[i];v[i]=v[j];v[j]=t;++i;--j; }
    }
    if(k<=j)hi=j;
    else if(k>=i)lo=i;
    else break;
  }
  return v[k];
}

API int raw_edge_score_abi(void) { return 2; }

API void raw_lab_mask(const float *image,size_t row_stride,int width,int height,
                      const float *median,double tolerance_l,double tolerance_c,
                      unsigned char *mask) {
  for(int y=0;y<height;++y) {
    const float *row=image+(size_t)y*row_stride;
    for(int x=0;x<width;++x) {
      const float *pixel=row+x*3;
      float l=fabsf(pixel[0]-median[0]);
      float a=pixel[1]-median[1],b=pixel[2]-median[2];
      float chroma=sqrtf(a*a+b*b);
      mask[(size_t)y*width+x]=(unsigned char)((double)l<=tolerance_l && (double)chroma<=tolerance_c);
    }
  }
}

static int histogram_rank(const size_t *hist,int bins,size_t rank) {
  size_t cumulative=0;
  for(int i=0;i<bins;++i) { cumulative+=hist[i];if(cumulative>rank)return i; }
  return bins-1;
}

API int raw_color_stats(const float *values,size_t count,int quantile_float32,float *median,double *spread) {
  if(!count)return 0;
  size_t hist[3][256]={{0}};
  for(size_t i=0;i<count;++i)for(int c=0;c<3;++c) {
    float v=values[i*3+c];
    if(!(v>=0.f && v<=255.f))return 0;
    int bin=(int)v;if(v!=(float)bin)return 0;
    ++hist[c][bin];
  }
  for(int c=0;c<3;++c) {
    int twice_median=histogram_rank(hist[c],256,(count-1)/2)+histogram_rank(hist[c],256,count/2);
    median[c]=(float)twice_median*.5f;
    size_t deviation[511]={0};
    for(int v=0;v<256;++v) {
      int d=v*2-twice_median;if(d<0)d=-d;
      deviation[d]+=hist[c][v];
    }
    double rank=quantile_float32?(double)((float)(count-1)*.9f):(double)(count-1)*.9;
    size_t low=(size_t)floor(rank),high=(size_t)ceil(rank);
    double a=(double)histogram_rank(deviation,511,low)*.5;
    double b=(double)histogram_rank(deviation,511,high)*.5;
    if(quantile_float32) {
      float t=(float)(rank-(double)low),first=(float)a,last=(float)b;
      spread[c]=(double)(t>=.5f?last-(last-first)*(1.f-t):first+(last-first)*t);
    } else {
      double t=rank-(double)low;
      spread[c]=t>=.5?b-(b-a)*(1.-t):a+(b-a)*t;
    }
  }
  return 1;
}

API void raw_edge_score(const float *contrast,size_t count,int base,double *scores) {
  const int required=base?47:35,required_sectors=base?7:5;
  for(size_t n=0;n<count;++n) {
    const float *a=contrast+n*72*3;double best=0.;
    for(int channel=0;channel<3;++channel) {
      int positive=0,negative=0;
      for(int d=0;d<72;++d) { float v=a[d*3+channel];positive+=v>=4.f;negative+=v<=-4.f; }
      if(positive<required && negative<required)continue;
      float values[72];
      for(int d=0;d<72;++d)values[d]=a[d*3+channel];
      float low=select_k(values,72,35),high=select_k(values,72,36);
      float median=(low+high)*.5f;
      float sign=median>0.f?1.f:median<0.f?-1.f:0.f;
      int support=0,sectors=0;float sum=0.f;
      for(int sector=0;sector<8;++sector) {
        int hits=0;
        for(int j=0;j<9;++j) {
          float v=a[(sector*9+j)*3+channel]*sign;
          hits+=v>=4.f;
          if(v<0.f)v=0.f;else if(v>90.f)v=90.f;
          sum+=sqrtf(v);
        }
        support+=hits;sectors+=hits>=3;
      }
      if(support<required || sectors<required_sectors)continue;
      /* NumPy keeps the per-channel mean float32, then uses double coverage. */
      double value=(double)(sum/72.f)*sqrt(18.)*((double)support/72.);
      if(value>best)best=value;
    }
    scores[n]=best;
  }
}

static int visible_nearest(const unsigned char *visible,int width,int height,float x,float y) {
  int ix=(int)lrintf(x),iy=(int)lrintf(y);
  return ix>=0 && iy>=0 && ix<width && iy<height && visible[iy*width+ix];
}

static void sample_linear(const float *image,int width,int height,float x,float y,float *output) {
  /* OpenCV INTER_LINEAR uses a 32-step interpolation table. */
  int qx=(int)lrintf(x*32.f),qy=(int)lrintf(y*32.f);
  int ix=(int)floor((double)qx/32.),iy=(int)floor((double)qy/32.);
  int fx=qx-ix*32,fy=qy-iy*32;
  float weights[4]={(float)((32-fx)*(32-fy))/1024.f,(float)(fx*(32-fy))/1024.f,
                    (float)((32-fx)*fy)/1024.f,(float)(fx*fy)/1024.f};
  for(int c=0;c<3;++c)output[c]=0.f;
  for(int j=0;j<2;++j)for(int i=0;i<2;++i) {
    if(ix+i<0 || iy+j<0 || ix+i>=width || iy+j>=height)continue;
    const float *pixel=image+((iy+j)*width+ix+i)*3;
    float w=weights[j*2+i];
    for(int c=0;c<3;++c)output[c]+=pixel[c]*w;
  }
}

API void raw_edge_score_full(const float *image,int width,int height,
                             const unsigned char *visible,const float *candidates,
                             size_t count,const float *directions,int base,double *scores) {
  for(size_t n=0;n<count;++n) {
    float contrast[72*3];const float *circle=candidates+n*3;
    for(int d=0;d<72;++d) {
      float dx=directions[d*2],dy=directions[d*2+1];
      float inner=circle[2]-3.f,outer=circle[2]+3.f;
      float xi=circle[0]+inner*dx,yi=circle[1]+inner*dy;
      float xo=circle[0]+outer*dx,yo=circle[1]+outer*dy;
      float a[3],b[3];
      if(!visible_nearest(visible,width,height,xi,yi) || !visible_nearest(visible,width,height,xo,yo)) {
        for(int c=0;c<3;++c)contrast[d*3+c]=0.f;
      } else {
        sample_linear(image,width,height,xi,yi,a);sample_linear(image,width,height,xo,yo,b);
        for(int c=0;c<3;++c)contrast[d*3+c]=a[c]-b[c];
      }
    }
    raw_edge_score(contrast,1,base,scores+n);
  }
}
