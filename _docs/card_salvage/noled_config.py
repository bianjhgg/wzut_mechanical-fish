"""Shared PC/OpenMV parameters; RGB/gray thresholds are 0..255, not LAB."""
VERSION = 'NOLED-1.0.0'
WIDTH, HEIGHT = 160, 120
DEFAULTS = {
    'white_gray_min':145, 'white_b_over_g_max':8, 'white_b_over_r_max':20,
    'black_gray_max':85, 'black_blue_max':55,
    'red_r_min':100, 'red_saturation_min':90,
    'seed_extent_min':40, 'seed_pixels_min':70, 'seed_elongation_min':3.0,
    'strip_extent_min':6, 'strip_pixels_min':8, 'strip_elongation_min':1.5,
    'strip_distance_max':5.0, 'line_rms_max':6.0,
    'search_half_width':8.0, 'side_support_distance':16.0, 'side_support_pixels':5,
    'black_width_min':6, 'black_width_max':24,
    'black_height_min':5, 'black_height_max':20,
    'black_pixels_min':20, 'black_pixels_max':260,
    'black_aspect_min':0.55, 'black_aspect_max':2.2, 'black_fill_min':0.35,
    'red_width_min':3, 'red_width_max':30, 'red_height_min':3, 'red_height_max':30,
    'red_pixels_min':15, 'red_aspect_min':0.5, 'red_aspect_max':2.0,
    'red_fill_min':0.3, 'red_distance_max':10.0, 'red_veto_margin':2,
    'lookahead_y':108, 'offset_min_normal_x':0.25,
}


class NoLEDConfig:
    def __init__(self, **values):
        for key in values:
            if key not in DEFAULTS:
                raise ValueError('Unknown noled parameter: '+key)
        for key in DEFAULTS:
            value = values.get(key, DEFAULTS[key])
            if not isinstance(value,(int,float)) or value<0:
                raise ValueError('Invalid noled parameter: '+key)
            if isinstance(DEFAULTS[key],int): value=int(value)
            setattr(self,key,value)
        for key in ('white_gray_min','white_b_over_g_max','white_b_over_r_max',
                    'black_gray_max','black_blue_max','red_r_min','red_saturation_min'):
            if getattr(self,key)>255: raise ValueError('Threshold exceeds 255: '+key)
        if self.lookahead_y>=HEIGHT: raise ValueError('lookahead_y exceeds frame')
        if self.offset_min_normal_x>1: raise ValueError('Invalid normal threshold')
        for prefix in ('black','red'):
            for item in ('width','height','aspect'):
                if getattr(self,prefix+'_'+item+'_min')>getattr(self,prefix+'_'+item+'_max'):
                    raise ValueError('Invalid min/max: '+prefix+'_'+item)
            if getattr(self,prefix+'_fill_min')>1: raise ValueError('Invalid fill')

    def as_dict(self):
        return {key:getattr(self,key) for key in DEFAULTS}
