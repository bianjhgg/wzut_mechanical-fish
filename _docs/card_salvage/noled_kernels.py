"""Fixed-buffer integer kernels. Viper on OpenMV, same source on CPython.

Only validated 160x120 RGB565 input is passed by noled_vision. No recursion,
per-pixel tuples, growing containers, or native find_blobs result lists.

SCAN_STEP: sampling stride for side_support only (1 = every pixel, 2 = every
other pixel in both axes). classify/connected/select_mask/crop_dark must stay
at stride 1, otherwise components fragment or stray labels leak into masks.
"""

# side_support 的采样步长：1=逐像素，2=隔一个取一个（默认 2 提速）
SCAN_STEP = 2

try:
    import micropython
    NATIVE = True
except ImportError:
    NATIVE = False
    class _Compat:
        @staticmethod
        def viper(function): return function
    micropython = _Compat()
    def ptr8(obj): return memoryview(obj).cast('B')
    def ptr16(obj): return memoryview(obj).cast('B').cast('H')
    def ptr32(obj): return memoryview(obj).cast('B').cast('i')


@micropython.viper
def clear_masks(masks,count:int):
    m=ptr8(masks)
    for i in range(count): m[i]=0


@micropython.viper
def classify(source, masks, parameters, count:int):
    src=ptr16(source); m=ptr8(masks)
    p=ptr32(parameters)
    for i in range(count):
        word=int(src[i])
        r5=(word>>11)&31; g6=(word>>5)&63; b5=word&31
        r=(r5<<3)|(r5>>2); g=(g6<<2)|(g6>>4); b=(b5<<3)|(b5>>2)
        gray=(77*r+150*g+29*b+128)>>8
        is_red=0
        if r>=int(p[5]) and r>=g and r>=b:
            low=b
            if g<b: low=g
            if 255*(r-low)>=int(p[6])*r:
                if g>=b:
                    if 2*(g-b)<=r-b: is_red=1
                else:
                    if 3*(b-g)<=r-g: is_red=1
        m[i]=0; m[i+count]=0; m[i+2*count]=0
        if is_red: m[i+2*count]=255
        if gray<=int(p[3]) and b<=int(p[4]): m[i+count]=255
        if not is_red and gray>=int(p[0]) and b<=g+int(p[1]) and b<=r+int(p[2]):
            m[i]=255


@micropython.viper
def connected(mask, queue, statistics, capacity:int) -> int:
    m=ptr8(mask); q=ptr16(queue); s=ptr32(statistics)
    width=160; height=120
    labels=0
    for start in range(width*height):
        if int(m[start])!=255: continue
        labels+=1
        if labels>capacity: return -1
        base=labels*10
        s[base]=width; s[base+1]=height
        for k in range(2,10): s[base+k]=0
        m[start]=labels; q[0]=start
        head=0; tail=1
        while head<tail:
            index=int(q[head]); head+=1
            y=index//width; x=index-y*width
            if x<int(s[base]): s[base]=x
            if y<int(s[base+1]): s[base+1]=y
            if x>int(s[base+2]): s[base+2]=x
            if y>int(s[base+3]): s[base+3]=y
            s[base+4]=int(s[base+4])+1
            s[base+5]=int(s[base+5])+x
            s[base+6]=int(s[base+6])+y
            s[base+7]=int(s[base+7])+x*x
            s[base+8]=int(s[base+8])+y*y
            s[base+9]=int(s[base+9])+x*y
            for dy in range(-1,2):
                ny=y+dy
                if ny<0 or ny>=height: continue
                for dx in range(-1,2):
                    nx=x+dx
                    if nx<0 or nx>=width: continue
                    ni=ny*width+nx
                    if int(m[ni])==255:
                        m[ni]=labels; q[tail]=ni; tail+=1
    return labels


@micropython.viper
def select_mask(mask, flags, count:int):
    m=ptr8(mask); f=ptr8(flags)
    for i in range(count):
        label=int(m[i])
        if label!=0 and int(f[label])!=0: m[i]=255
        else: m[i]=0


@micropython.viper
def crop_dark(mask, coefficients):
    m=ptr8(mask)
    c=ptr32(coefficients)
    nx=int(c[0]); ny=int(c[1]); rho=int(c[2]); half=int(c[3])
    width=160; height=120
    for y in range(height):
        for x in range(width):
            d=nx*x+ny*y-rho
            if d<0: d=-d
            if d>half: m[y*width+x]=0


@micropython.viper
def side_support(mask, parameters) -> int:
    m=ptr8(mask)
    p=ptr32(parameters)
    cx=int(p[0]); ux=int(p[1]); uy=int(p[2]); radius=int(p[3]); distance=int(p[4])
    width=160; height=120
    step=int(SCAN_STEP)
    if step<1:
        step=1
    left=0; right=0
    y=0
    while y<height:
        x=0
        row=y*width
        while x<width:
            if int(m[row+x])!=0:
                projection=ux*x+uy*y-cx
                # cx is the Q12 scalar projection of the candidate centroid.
                if projection<=-radius and projection>=-radius-distance: left+=1
                if projection>=radius and projection<=radius+distance: right+=1
            x+=step
        y+=step
    return (left<<16)|right
