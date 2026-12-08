"""OpenMV H7 Plus no-LED vision, RGB565 160x120. No camera/servo/UART access.

Fixed masks, BFS queue, statistics and result slots are created once. Python
geometry arithmetic can still allocate small scalar objects (not heap-free).
Call process before drawing on the input. The returned result is reused.
"""
from array import array
import math
from noled_config import NoLEDConfig, VERSION, WIDTH, HEIGHT
import noled_kernels as kernels

PIXELS=WIDTH*HEIGHT
MAX_COMPONENTS=96
MAX_STRIP_BLOBS=8
MAX_MARKERS=4
Q=4096
GREEN=(0,255,0)
BLUE=(0,180,255)
RED=(255,0,0)
CYAN=(0,255,255)


class Blob:
    def __init__(self):
        self.x=self.y=self.w=self.h=self.pixels=0
        self.cx=self.cy=0.0
        self.support_before=self.support_after=0

    def load(self, stats, label):
        b=label*10
        self.x,self.y=stats[b],stats[b+1]
        self.w,self.h=stats[b+2]-self.x+1,stats[b+3]-self.y+1
        self.pixels=stats[b+4]
        self.cx,self.cy=stats[b+5]/self.pixels,stats[b+6]/self.pixels
        self.support_before=self.support_after=0


class BlobSet:
    def __init__(self,capacity):
        self.items=[Blob() for _ in range(capacity)]
        self.count=0
        self.capacity=capacity

    def add(self,stats,label):
        if self.count>=self.capacity: return False
        self.items[self.count].load(stats,label)
        self.count+=1
        return True


class Line:
    def __init__(self): self.clear()

    def clear(self):
        self.valid=False
        self.cx=self.cy=self.ux=self.uy=self.nx=self.ny=self.rho=None
        self.heading_deg=self.normal_error_px=self.rms_px=None
        self.x1=self.y1=self.x2=self.y2=None
        self.offset_valid=False
        self.offset_px=None
        self.direction_ambiguous=True


class Result:
    def __init__(self):
        self.version=VERSION
        self.frame_id=0
        self.strip=BlobSet(MAX_STRIP_BLOBS)
        self.black=BlobSet(MAX_MARKERS)
        self.red=BlobSet(MAX_MARKERS)
        self.line=Line()
        self.clear()

    def clear(self):
        self.state='NO_STRIP'
        self.detail=''
        self.strip_found=False
        self.strip.count=self.black.count=self.red.count=0
        self.black_vetoed_by_red=0
        self.line.clear()


class _Geometry:
    def set_moments(self,n,sx,sy,sxx,syy,sxy):
        self.cx,self.cy=sx/n,sy/n
        vx=max(0.0,sxx/n-self.cx*self.cx)
        vy=max(0.0,syy/n-self.cy*self.cy)
        cov=sxy/n-self.cx*self.cy
        disc=math.sqrt((vx-vy)*(vx-vy)+4*cov*cov)
        self.major=max(0.0,(vx+vy+disc)*0.5)
        minor=max(0.0,(vx+vy-disc)*0.5)
        angle=0.5*math.atan2(2*cov,vx-vy)
        self.ux,self.uy=math.cos(angle),math.sin(angle)
        self.rms=math.sqrt(minor)
        self.elongation=math.sqrt((self.major+0.25)/(minor+0.25))

    def load(self,stats,label):
        b=label*10
        self.set_moments(stats[b+4],stats[b+5],stats[b+6],stats[b+7],stats[b+8],stats[b+9])


class NoLEDVision:
    def __init__(self,config=None):
        self._masks=bytearray(PIXELS*3)
        view=memoryview(self._masks)
        self.white_mask=view[:PIXELS]
        self.black_mask=view[PIXELS:PIXELS*2]
        self.red_mask=view[PIXELS*2:PIXELS*3]
        self._queue=array('H',[0]*PIXELS)
        self._ws=array('i',[0]*((MAX_COMPONENTS+1)*10))
        self._bs=array('i',[0]*((MAX_COMPONENTS+1)*10))
        self._rs=array('i',[0]*((MAX_COMPONENTS+1)*10))
        self._wf=bytearray(MAX_COMPONENTS+1)
        self._bf=bytearray(MAX_COMPONENTS+1)
        self._rf=bytearray(MAX_COMPONENTS+1)
        self._thresholds=array('i',[0]*7)
        self._crop=array('i',[0]*4)
        self._support=array('i',[0]*5)
        self._geometry=_Geometry()
        self.result=Result()
        self.set_config(config if config is not None else NoLEDConfig())

    def set_config(self,config):
        """Apply once at startup or outside the control-critical frame section."""
        self.config=config
        self._thresholds[0]=config.white_gray_min
        self._thresholds[1]=config.white_b_over_g_max
        self._thresholds[2]=config.white_b_over_r_max
        self._thresholds[3]=config.black_gray_max
        self._thresholds[4]=config.black_blue_max
        self._thresholds[5]=config.red_r_min
        self._thresholds[6]=config.red_saturation_min
        self.reset()

    def reset(self):
        self._clear_state()
        kernels.clear_masks(self._masks,PIXELS*3)

    def _clear_state(self):
        self.result.clear()
        for i in range(MAX_COMPONENTS+1):
            self._wf[i]=self._bf[i]=self._rf[i]=0

    def _fail(self,state,detail):
        self.result.clear()
        kernels.clear_masks(self._masks,PIXELS*3)
        self.result.state=state
        self.result.detail=detail
        return self.result

    def process(self,image):
        """Board entry; original RGB565 image is read only."""
        if image.width()!=WIDTH or image.height()!=HEIGHT:
            raise ValueError('NoLED requires native RGB565 160x120')
        if not kernels.NATIVE:
            raise RuntimeError('PC replay uses process_rgb565(array_H), not process(img)')
        import image as omv_image
        if image.format()!=omv_image.RGB565 or image.size()!=PIXELS*2:
            raise ValueError('NoLED requires an uncompressed RGB565 image')
        return self._run(image)

    def process_rgb565(self,pixels):
        """PC/test entry: packed array('H') containing exactly 19200 pixels."""
        if len(pixels)!=PIXELS or getattr(pixels,'itemsize',0)!=2:
            raise ValueError('Expected 19200 packed RGB565 uint16 pixels')
        return self._run(pixels)

    def _fit_line(self):
        g=self._geometry
        r=self.result
        line=r.line
        line.cx,line.cy=g.cx,g.cy
        ux,uy=g.ux,g.uy
        if uy>0 or (abs(uy)<0.000001 and ux<0): ux,uy=-ux,-uy
        line.ux,line.uy=ux,uy
        nx,ny=-uy,ux
        # Orient the dominant normal component positive, including horizontal lines.
        if (abs(nx)>=abs(ny) and nx<0) or (abs(ny)>abs(nx) and ny<0): nx,ny=-nx,-ny
        line.nx,line.ny=nx,ny
        line.rho=nx*g.cx+ny*g.cy
        line.normal_error_px=line.rho-nx*79.5-ny*59.5
        line.heading_deg=math.atan2(ux,-uy)*180/math.pi
        line.direction_ambiguous=abs(uy)<0.25
        line.rms_px=g.rms
        tmin,tmax=-1000000.0,1000000.0
        if abs(ux)>0.000001:
            a,b=-g.cx/ux,(159-g.cx)/ux
            tmin=max(tmin,min(a,b)); tmax=min(tmax,max(a,b))
        if abs(uy)>0.000001:
            a,b=-g.cy/uy,(119-g.cy)/uy
            tmin=max(tmin,min(a,b)); tmax=min(tmax,max(a,b))
        line.x1=max(0,min(159,int(round(g.cx+tmin*ux))))
        line.y1=max(0,min(119,int(round(g.cy+tmin*uy))))
        line.x2=max(0,min(159,int(round(g.cx+tmax*ux))))
        line.y2=max(0,min(119,int(round(g.cy+tmax*uy))))
        line.valid=g.rms<=self.config.line_rms_max
        if line.valid and abs(nx)>=self.config.offset_min_normal_x and abs(nx)>0.000001:
            x=(line.rho-ny*self.config.lookahead_y)/nx
            if 0<=x<=159:
                line.offset_valid=True
                line.offset_px=x-79.5

    def _red_overlap(self,blob):
        margin=self.config.red_veto_margin
        for i in range(self.result.red.count):
            red=self.result.red.items[i]
            if (blob.x<=red.x+red.w-1+margin and blob.x+blob.w-1>=red.x-margin and
                    blob.y<=red.y+red.h-1+margin and blob.y+blob.h-1>=red.y-margin):
                return True
        return False

    def _run(self,source):
        r=self.result
        r.frame_id=(r.frame_id+1)&65535
        self._clear_state()
        p=self.config
        kernels.classify(source,self._masks,self._thresholds,PIXELS)
        count=kernels.connected(self.white_mask,self._queue,self._ws,MAX_COMPONENTS)
        if count<0: return self._fail('LIMIT','white_components')
        anchor=0; best=-1.0
        g=self._geometry
        for label in range(1,count+1):
            b=label*10
            w,h=self._ws[b+2]-self._ws[b]+1,self._ws[b+3]-self._ws[b+1]+1
            if self._ws[b+4]<p.seed_pixels_min or max(w,h)<p.seed_extent_min: continue
            g.load(self._ws,label)
            if g.elongation>=p.seed_elongation_min and g.major>best:
                anchor,best=label,g.major
        if not anchor:
            return self._fail('NO_STRIP','no_elongated_seed')
        g.load(self._ws,anchor)
        ax,ay,anx,any_=g.cx,g.cy,-g.uy,g.ux
        n=sx=sy=sxx=syy=sxy=0
        for label in range(1,count+1):
            b=label*10
            w,h=self._ws[b+2]-self._ws[b]+1,self._ws[b+3]-self._ws[b+1]+1
            if self._ws[b+4]<p.strip_pixels_min or max(w,h)<p.strip_extent_min: continue
            g.load(self._ws,label)
            if g.elongation<p.strip_elongation_min: continue
            if abs(anx*(g.cx-ax)+any_*(g.cy-ay))>p.strip_distance_max: continue
            if not r.strip.add(self._ws,label): return self._fail('LIMIT','strip_result_slots')
            self._wf[label]=1
            n+=self._ws[b+4]; sx+=self._ws[b+5]; sy+=self._ws[b+6]
            sxx+=self._ws[b+7]; syy+=self._ws[b+8]; sxy+=self._ws[b+9]
        if not n: return self._fail('NO_STRIP','no_coherent_components')
        kernels.select_mask(self.white_mask,self._wf,PIXELS)
        g.set_moments(n,sx,sy,sxx,syy,sxy)
        self._fit_line()
        r.strip_found=True
        if not r.line.valid:
            r.state='LINE_UNRELIABLE'; r.detail='line_rms'
            kernels.clear_masks(self.black_mask,PIXELS)
            kernels.clear_masks(self.red_mask,PIXELS)
            return r
        line=r.line
        count=kernels.connected(self.red_mask,self._queue,self._rs,MAX_COMPONENTS)
        if count<0: return self._fail('LIMIT','red_components')
        for label in range(1,count+1):
            b=label*10; n=self._rs[b+4]
            x,y=self._rs[b],self._rs[b+1]
            w,h=self._rs[b+2]-x+1,self._rs[b+3]-y+1
            if not (p.red_width_min<=w<=p.red_width_max and p.red_height_min<=h<=p.red_height_max and
                    n>=p.red_pixels_min and p.red_aspect_min<=w/h<=p.red_aspect_max and n/(w*h)>=p.red_fill_min): continue
            cx,cy=self._rs[b+5]/n,self._rs[b+6]/n
            if abs(line.nx*cx+line.ny*cy-line.rho)>p.red_distance_max: continue
            if not r.red.add(self._rs,label): return self._fail('LIMIT','red_result_slots')
            self._rf[label]=1
        kernels.select_mask(self.red_mask,self._rf,PIXELS)
        self._crop[0]=int(round(line.nx*Q)); self._crop[1]=int(round(line.ny*Q))
        self._crop[2]=int(round(line.rho*Q)); self._crop[3]=int(round(p.search_half_width*Q))
        kernels.crop_dark(self.black_mask,self._crop)
        count=kernels.connected(self.black_mask,self._queue,self._bs,MAX_COMPONENTS)
        if count<0: return self._fail('LIMIT','black_components')
        for label in range(1,count+1):
            b=label*10; n=self._bs[b+4]
            x,y=self._bs[b],self._bs[b+1]
            w,h=self._bs[b+2]-x+1,self._bs[b+3]-y+1
            if not (p.black_width_min<=w<=p.black_width_max and p.black_height_min<=h<=p.black_height_max and
                    p.black_pixels_min<=n<=p.black_pixels_max and
                    p.black_aspect_min<=w/h<=p.black_aspect_max and n/(w*h)>=p.black_fill_min): continue
            # Reuse one existing result slot as scratch; count only after all gates.
            if r.black.count>=r.black.capacity: return self._fail('LIMIT','black_result_slots')
            blob=r.black.items[r.black.count]
            blob.load(self._bs,label)
            if self._red_overlap(blob):
                r.black_vetoed_by_red+=1
                continue
            radius=abs(line.ux)*(w-1)*0.5+abs(line.uy)*(h-1)*0.5
            self._support[0]=int(round((line.ux*blob.cx+line.uy*blob.cy)*Q))
            self._support[1]=int(round(line.ux*Q)); self._support[2]=int(round(line.uy*Q))
            self._support[3]=int(round(radius*Q)); self._support[4]=int(round(p.side_support_distance*Q))
            support=kernels.side_support(self.white_mask,self._support)
            blob.support_before,blob.support_after=support>>16,support&65535
            if min(blob.support_before,blob.support_after)<p.side_support_pixels: continue
            self._bf[label]=1
            r.black.count+=1
        kernels.select_mask(self.black_mask,self._bf,PIXELS)
        if r.black.count and r.red.count: r.state='BOTH'
        elif r.black.count: r.state='BLACK_MARKER'
        elif r.red.count: r.state='RED_INTERFERENCE'
        else: r.state='OK'
        return r

    def draw_debug(self,image):
        """Board overlay only, after every detector has finished reading pixels."""
        r=self.result
        if r.state in ('NO_STRIP','LIMIT'): return
        for i in range(r.strip.count):
            b=r.strip.items[i]
            image.draw_rectangle(b.x,b.y,b.w,b.h,color=GREEN)
        for group,color in ((r.black,RED),(r.red,BLUE)):
            for i in range(group.count):
                b=group.items[i]
                image.draw_rectangle(b.x,b.y,b.w,b.h,color=color)
                image.draw_cross(int(round(b.cx)),int(round(b.cy)),color=color,size=5)
        if r.line.valid:
            image.draw_line(r.line.x1,r.line.y1,r.line.x2,r.line.y2,color=CYAN)
