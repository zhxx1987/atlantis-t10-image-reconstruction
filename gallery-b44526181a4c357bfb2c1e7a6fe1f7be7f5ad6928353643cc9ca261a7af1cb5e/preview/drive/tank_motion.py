"""T10 game-ready kinematics. CPython and browser Pyodide share this module.

Display units are retained from the reference reconstruction. This is a
fixed-step vehicle controller, not a claim of suspension/ballistics simulation.
"""
import math
from terrain_contact import Suspension

H = 1 / 120
CLAMP = lambda x,a,b: max(a,min(b,x))
WRAP = lambda a: (a+math.pi)%(2*math.pi)-math.pi
# Match the Gallery T10 drive_core.py response in units relative to track gauge.
# This reconstruction retains its authoring units; do not rescale the asset.
GAUGE = .498
REFERENCE_SCALE = GAUGE/3.3
FORWARD, REVERSE = 6.4*REFERENCE_SCALE, 3.2*REFERENCE_SCALE
ACCEL, COAST, BRAKE = 3.2*REFERENCE_SCALE, 2.1*REFERENCE_SCALE, 10.5*REFERENCE_SCALE

def approach(value,target,step):
    return value+CLAMP(target-value,-step,step)


def minimum_pitch(yaw):
    # Clearance envelope for this reconstructed hull and aft external drums.
    t=CLAMP((abs(yaw)-1.35)/.85,0.,1.)
    return -.115+.155*t*t*(3.-2.*t)


class Runtime:
    def __init__(self, config=None):
        self.config=config or {}; self.reset()

    def reset(self):
        self.keys=set(); self.x=self.z=self.heading=self.speed=self.distance=0.
        self.yaw=self.pitch=self.aim_yaw=self.aim_pitch=0.
        self.hatch=self.hatch_target=self.driver_hatch=0.; self.zoom=2.7; self.view=0
        self.time=self.accumulator=0.; self.shot_time=-100.; self.shots=0
        self.left=self.right=0.; self.recoil=self.kick=self.heave=self.roll=0.
        self.left_speed=self.right_speed=self.omega=self.acceleration=0.
        self.braking=self.reverse_braking=False;self.enabled=True;self.fire_requested=False
        self.zoom=9.6*REFERENCE_SCALE
        self.events=[]
        initial=self.config.get('initial',{})
        self.x=float(initial.get('x',0));self.z=float(initial.get('z',0));self.speed=float(initial.get('speed',0))
        self.heading=float(initial.get('heading',0));self.aim_yaw=self.heading
        self.left_speed=self.right_speed=self.speed
        self.terrain=self.config.get('terrain',{'kind':'course'})
        self.suspension=Suspension(self.terrain,initial)
        self.suspension.wheels=self.suspension.sample(self.x,self.z,self.heading)
        self.suspension.contact_count=sum(w['contact'] for w in self.suspension.wheels)
        self.heave=self.suspension.y;self.roll=self.suspension.roll

    def step(self, events, elapsed):
        self.events=[]
        for e in events:
            kind=e.get('type')
            if kind=='key':
                code=e.get('code');down=bool(e.get('down'))
                if down:
                    fresh=code not in self.keys;self.keys.add(code)
                    if fresh and code=='KeyH':self.hatch_target=1.-self.hatch_target
                    if fresh and code=='KeyV':self.view=(self.view+1)%3
                    if fresh and code=='KeyR':self.reset()
                else:self.keys.discard(code)
            elif kind=='release': self.keys.clear();self.fire_requested=False
            elif kind=='mode': self.enabled=bool(e.get('enabled'))
            elif kind=='aim':
                self.aim_yaw=WRAP(self.aim_yaw-float(e.get('dx',0))*.0032)
                self.aim_pitch=CLAMP(self.aim_pitch-float(e.get('dy',0))*.0024,-.18,.43)
            elif kind=='zoom':self.zoom=CLAMP(self.zoom*math.exp(float(e.get('delta',0))*.001),.7,7.)
            elif kind=='fire':self.fire_requested=True
            elif kind=='stopfire':self.fire_requested=False
        self.accumulator+=CLAMP(float(elapsed),0.,.25)
        while self.accumulator+1e-12>=H:
            self.tick(H);self.accumulator-=H
        return self.snapshot()

    def tick(self,dt):
        self.time+=dt
        throttle=int('KeyW' in self.keys)-int('KeyS' in self.keys)
        steer=int('KeyA' in self.keys)-int('KeyD' in self.keys)
        if not self.enabled:throttle=steer=0
        opposed=throttle*self.speed < -1e-10
        stopping=self.reverse_braking and any(abs(v)>1e-10 for v in (self.speed,self.left_speed,self.right_speed))
        self.reverse_braking=bool(throttle and (opposed or stopping))
        self.braking=bool('Space' in self.keys or not self.enabled or self.reverse_braking)
        target=throttle*(FORWARD if throttle>=0 else REVERSE)
        differential=steer*(1.65*REFERENCE_SCALE+.22*abs(target))
        # +Y yaw puts the authored +Z belt on the outside of a left turn.
        for key,goal in (('left_speed',target+differential),('right_speed',target-differential)):
            rate=BRAKE if self.braking else ACCEL if goal else COAST
            setattr(self,key,approach(getattr(self,key),0. if self.braking else goal,rate*dt))
        traction=self.suspension.contact_count/14
        old_speed=self.speed
        rate=BRAKE if self.braking else ACCEL if throttle else COAST
        self.speed=approach(self.speed,.5*(self.left_speed+self.right_speed),rate*traction*dt)
        self.omega=approach(self.omega,(self.left_speed-self.right_speed)/GAUGE,3.*traction*dt)
        self.acceleration=(self.speed-old_speed)/dt
        mid=self.heading+.5*dt*self.omega
        self.x+=math.cos(mid)*self.speed*dt
        self.z-=math.sin(mid)*self.speed*dt
        self.heading=WRAP(self.heading+self.omega*dt)
        self.distance+=self.speed*dt
        # Authoring names put "left" at +Z. The +Z run travels farther
        # under positive rotation about +Y; the -Z run travels less.
        self.left+=self.left_speed*dt
        self.right+=self.right_speed*dt
        next_yaw=WRAP(self.yaw+CLAMP(WRAP(self.aim_yaw-self.heading-self.yaw),-1.5*dt,1.5*dt))
        driver_target=self.hatch_target if abs(next_yaw)>.55 else 0.
        self.driver_hatch+=CLAMP(driver_target-self.driver_hatch,-.8*dt,.8*dt)
        # Close the driver's lid before traversing the barrel across it.
        if abs(next_yaw)<.55 and self.driver_hatch>.001:next_yaw=self.yaw
        required=minimum_pitch(next_yaw)
        target_pitch=CLAMP(self.aim_pitch,required,.29)
        self.pitch+=CLAMP(target_pitch-self.pitch,-.82*dt,.82*dt)
        # Elevate before entering an obstructed rear sector, rather than
        # snapping the barrel through a drum and correcting it afterwards.
        if self.pitch+1e-10>=required:self.yaw=next_yaw
        self.hatch+=CLAMP(self.hatch_target-self.hatch,-.65*dt,.65*dt)
        if self.fire_requested and self.enabled and self.time-self.shot_time>=.55:
            self.shot_time=self.time;self.shots+=1
            self.events.append(dict(type='shot',number=self.shots,time=self.time))
        self.fire_requested=False
        age=self.time-self.shot_time
        self.recoil=-.026*math.sin(math.pi*min(age/.075,1)/2) if age<.075 else -.026*math.exp(-(age-.075)*12)
        self.kick=.009*math.exp(-age*7)*math.sin(age*24)
        self.suspension.step(self.x,self.z,self.heading,dt,
            acceleration=self.acceleration/REFERENCE_SCALE,speed=self.speed/REFERENCE_SCALE,omega=self.omega)
        self.heave=self.suspension.y;self.roll=self.suspension.roll

    def snapshot(self):
        age=self.time-self.shot_time
        return dict(time=self.time,x=self.x,z=self.z,heading=self.heading,speed=self.speed,
            omega=self.omega,acceleration=self.acceleration,left_speed=self.left_speed,right_speed=self.right_speed,
            braking=self.braking,reverse_braking=self.reverse_braking,enabled=self.enabled,
            look=self.aim_yaw,tilt=self.aim_pitch,
            turret=self.yaw,pitch=self.pitch,recoil=self.recoil,hatch=self.hatch,driver_hatch=self.driver_hatch,
            left=self.left,right=self.right,kick=self.kick,heave=self.heave,roll=self.roll,
            zoom=self.zoom,view=self.view,shots=self.shots,flash=max(0.,1.-age/.09),
            shot_age=age,smoke=max(0.,1.-age/1.7),
            body_pitch=self.suspension.pitch,vertical_speed=self.suspension.vy,
            contacts=self.suspension.contact_count,wheels=self.suspension.wheels,
            terrain=self.terrain,
            events=list(self.events),keys=sorted(self.keys))


def create_runtime(config):return Runtime(config)
