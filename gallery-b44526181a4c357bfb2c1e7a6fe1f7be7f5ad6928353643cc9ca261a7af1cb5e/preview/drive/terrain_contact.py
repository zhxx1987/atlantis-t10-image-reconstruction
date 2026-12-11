"""Deterministic game suspension on a shared rendered height field (not PhysX).

Authoring units and fixed 120 Hz integration match tank_motion. A preload at
nominal ride height, unilateral spring/damper contacts, and gravity produce
actual airborne intervals and damped landing. No periodic suspension animation.
"""
import math

WHEEL_X=(-.70225,-.56875,-.42525,-.2835,-.14,0.,.14175)
COM_X=sum(WHEEL_X)/7
COM_Z=.016
BASE_GROUND=-.313
TRAVEL=.027
GRAVITY=1.2


def _height(x,z,terrain):
    kind=terrain.get('kind','course')
    y=BASE_GROUND
    if kind=='slope':
        y+=terrain.get('slope',.10)*x
    elif kind=='bump':
        u=(x-terrain.get('x',.35))/terrain.get('radius',.22)
        v=(z-terrain.get('z',.265))/terrain.get('width',.19)
        if abs(u)<1 and abs(v)<1:
            y+=terrain.get('height',.024)*(.5+.5*math.cos(math.pi*u))*(.5+.5*math.cos(math.pi*v))
    elif kind=='drop':
        y+=terrain.get('height',.10) if x<terrain.get('edge',.4) else 0.
    elif kind=='course':
        t=max(0.,min(1.,(x-1.)/1.2))
        y+=.10*t*t*(3.-2.*t)
        u=(x-2.8)/.25;v=(z-.265)/.19
        if abs(u)<1 and abs(v)<1:y+=.024*(.5+.5*math.cos(math.pi*u))*(.5+.5*math.cos(math.pi*v))
        if x>4.5:y-=.10
    return y


def height(x,z,terrain):
    """Contact with the exact piecewise-linear triangles drawn by mesh()."""
    step=.05;i=math.floor((x+3)/step);j=math.floor((z+3)/step)
    x0=-3+i*step;z0=-3+j*step;u=(x-x0)/step;v=(z-z0)/step
    a=_height(x0,z0,terrain);b=_height(x0+step,z0,terrain)
    c=_height(x0,z0+step,terrain);d=_height(x0+step,z0+step,terrain)
    if u+v<=1:return a+u*(b-a)+v*(c-a)
    return d+(1-u)*(c-d)+(1-v)*(b-d)


def mesh(terrain,step=.05):
    # Terrain height samples are produced by the contact function itself, then
    # sent to the renderer. No separate look-alike JS terrain implementation.
    nx,nz=220,120
    positions=[];indices=[]
    for j in range(nz+1):
        z=-3+j*step
        for i in range(nx+1):
            x=-3+i*step;positions.extend((x,_height(x,z,terrain),z))
    for j in range(nz):
        for i in range(nx):
            a=j*(nx+1)+i;b=a+nx+1
            indices.extend((a,b,a+1,a+1,b,b+1))
    return dict(position=positions,index=indices)


class Suspension:
    def __init__(self,terrain,initial):
        self.terrain=terrain
        self.y=height(initial.get('x',0)+COM_X,initial.get('z',0)+COM_Z,terrain)-BASE_GROUND+initial.get('lift',0)
        self.vy=self.pitch=self.roll=self.pitch_rate=self.roll_rate=0.
        self.previous={};self.wheels=[];self.contact_count=0

    def sample(self,x,z,heading,update=False,dt=1/120):
        cp,sp=math.cos(self.pitch),math.sin(self.pitch)
        cr,sr=math.cos(self.roll),math.sin(self.roll)
        ch,sh=math.cos(heading),math.sin(heading)
        rows=[]
        for side,zz in (('left',.265),('right',-.233)):
            for i,xx in enumerate(WHEEL_X):
                dx,dz=xx-COM_X,zz-COM_Z
                # Full Ry*Rx*Rz wheel-centre transform about the vehicle's COM.
                # Suspension travels along the body's local Y. Iterate its
                # ground query so inclined/rolled offsets move the contact XZ
                # consistently with the GPU wheel centre.
                a=cp*dx-sp*(-.24675)
                b=cr*(sp*dx+cp*(-.24675))-sr*dz
                c=sr*(sp*dx+cp*(-.24675))+cr*dz
                wx0=x+ch*COM_X+sh*COM_Z+ch*a+sh*c
                wz0=z-sh*COM_X+ch*COM_Z-sh*a+ch*c
                yaxis_x=-ch*sp+sh*sr*cp;yaxis_z=sh*sp+ch*sr*cp
                offset=0.
                for _ in range(4):
                    wx=wx0+yaxis_x*offset;wz=wz0+yaxis_z*offset
                    gy=height(wx,wz,self.terrain)
                    offset=max(-TRAVEL,min(TRAVEL,(gy+.06625-self.y-b)/max(.5,cp*cr)))
                wx=wx0+yaxis_x*offset;wz=wz0+yaxis_z*offset
                gy=height(wx,wz,self.terrain)
                delta=gy+.06625-(self.y+b)
                ident=f'{side}_roadwheel_{i+1:02d}_axle'
                rate=(delta-self.previous.get(ident,delta))/dt
                force=max(0.,min(2.,GRAVITY/14+16.*delta+1.6*rate)) if delta>=-TRAVEL else 0.
                if update:self.previous[ident]=delta
                mount_y=self.y+b
                # At full extension an airborne wheel must follow its mount;
                # it must not teleport down to the surface.
                rows.append(dict(id=ident,side=side,index=i+1,x=wx,z=wz,ground=gy,
                    offset=offset,contact=force>1e-7 and abs(mount_y+offset*cp*cr-.06625-gy)<.003,force=force,
                    gap=mount_y+offset*cp*cr-.06625-gy,dx=dx,dz=dz))
        return rows

    def step(self,x,z,heading,dt,*,acceleration=0.,speed=0.,omega=0.):
        rows=self.sample(x,z,heading,True,dt)
        self.vy+=(sum(r['force'] for r in rows)-GRAVITY)*dt
        grounded=sum(r['contact'] for r in rows)/14
        # Gallery-style load transfer drives the same damped contact body,
        # rather than applying an unrelated cosmetic rotation to the hull.
        transfer=max(-.075,min(.035,acceleration*.009))*grounded
        lateral=max(-.07,min(.07,speed*omega*.012))*grounded
        self.pitch_rate+=(sum(r['force']*r['dx'] for r in rows)/.10-.4*self.pitch_rate+36.*transfer)*dt
        self.roll_rate+=(sum(-r['force']*r['dz'] for r in rows)/.04-.4*self.roll_rate-36.*lateral)*dt
        self.y+=self.vy*dt
        self.pitch+=self.pitch_rate*dt;self.roll+=self.roll_rate*dt
        # The contact impulse belongs to the completed fixed step. Reusing it
        # here avoids differentiating the post-integration position against
        # this same step's pre-integration sample (which unloads a whole tank
        # spuriously on a constant slope).
        forces={r['id']:r['force'] for r in rows}
        self.wheels=self.sample(x,z,heading)
        for row in self.wheels:
            row['force']=forces[row['id']]
            row['contact']=row['force']>1e-7 and abs(row['gap'])<.003
        self.contact_count=sum(r['contact'] for r in self.wheels)
        return self.wheels
