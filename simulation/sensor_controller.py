"""Experimental controller: positive lateral offset means line lies left of robot.
No oracle position is accepted by the controller."""
import math
class Controller:
    def __init__(self,target=0):
        self.target=target
        self.offset=0.
        self.heading=0.
        self.last_side=0
        self.last_b=self.last_d=100.
        self.lost=0.
    def step(self,b,d,yaw_rate,v,dt,speed):
        self.heading+=yaw_rate*dt
        # Darker B implies line left, darker D implies line right.
        contrast=(d-b)/100
        if abs(contrast)>.12:
            self.last_side=1 if contrast>0 else -1
        self.offset-=v*math.sin(self.heading)*dt
        if min(b,d)<85:
            self.lost=0.
            observed=20*contrast
            self.offset+=.35*(observed-self.offset)
            self.heading*=.98
        else:
            self.lost+=dt
            if self.last_side:
                self.offset=self.last_side*max(20,abs(self.offset))
        error=self.offset-self.target
        omega=max(-2.5,min(2.5,.045*error-.4*yaw_rate))
        forward=speed/(1+abs(omega)*.8)
        if self.lost>.1: forward=min(forward,100)
        if self.lost>3: return 0.,0.
        self.last_b,self.last_d=b,d
        return forward-72*omega,forward+72*omega
