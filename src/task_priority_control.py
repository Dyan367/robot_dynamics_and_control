"""
Robot Dynamics and Control Assignment 1d: kinematic task-priority control
-------------------------------------------------------------------------------
DESCRIPTION:
4-DoF planar robot arm model with shoulder and elbow joints. The code includes
a simulation environment and visualisation of the robot.

The robot is a classic position-controlled robot:
- Measured joint angle vector q is provided each sample time.
- Calculate the joint velocity dq in each sample time to be sent to the robot.

Important variables:
q[0] -> shoulder joint configuration
q[1] -> first elbow joint configuration
q[2] -> second elbow joint configuration
q[3] -> third elbow joint configuration
p[0] -> endpoint x position
p[1] -> endpoint y position

TASK:
Make the robot track a given endpoint reference trajectory with the primary
endpoint (end of the kinematic chain) by using a kinematic control (i.e., PID
controller). This robot structure has two redundant degrees of freedom. Use
null-space control to make the second elbow (secondary endpoint) track position
[0,0] as a secondary task to the primary endpoint task.
-------------------------------------------------------------------------------


INSTURCTOR: Luka Peternel
e-mail: l.peternel@tudelft.nl

"""



import numpy as np
import math
import matplotlib.pyplot as plt
import pygame





'''ROBOT MODEL'''

class robot_arm_2dof:
    def __init__(self, l):
        self.l = l # link length
        
        self.q = np.array([0.0, 0.0, 0.0, 0.0]) # joint position
        self.dq = np.array([0.0, 0.0,0.0, 0.0]) # joint veloctiy


    
    # forward kinematics (until the second elbow, i.e., secondary endpoint)
    def FK2(self):
        p = np.zeros([2]) # endpoint position
        '''*********** Student should fill in ***********'''
        p01 = self.l[0] * np.array([np.cos(self.q[0]),np.sin(self.q[0])]) #Joint 0 to Joint 1 position vector
        p12 = self.l[1] * np.array([np.cos(self.q[0]+self.q[1]),np.sin(self.q[0]+self.q[1])]) #Joint 1 to End Effector position vector
        p = p01 + p12
        '''*********** Student should fill in ***********'''
        return p
    

    
    # Jacobian matrix (until the second elbow, i.e., secondary endpoint)
    def Jacobian2(self):
        '''*********** Student should fill in ***********'''
        j1 = -self.l[0]*(np.sin(self.q[0]) + np.sin(self.q[0]+self.q[1]))
        j2 = -self.l[1]*np.sin(self.q[0]+self.q[1])
        j3 =  self.l[0]*(np.cos(self.q[0])+np.cos(self.q[0]+self.q[1]))
        j4 =  self.l[1]*np.cos(self.q[0]+self.q[1])
        J  = np.array([[j1,j2],[j3,j4]])
        '''*********** Student should fill in ***********'''
        return J
    
    
    # forward kinematics (until the end of the chain, i.e., primary endpoint)
    def FK4(self):
        p = np.zeros([2]) # endpoint position
        '''*********** Student should fill in ***********'''
        p12 = self.FK2()
        a3 = self.q[0]+self.q[1]+self.q[2] #relative angle of 3rd link
        a4 = self.q[0]+self.q[1]+self.q[2]+self.q[3] #relative angle of 4th link
        p23 = self.l[2] * np.array([np.cos(a3),np.sin(a3)])
        p34 = self.l[3] * np.array([np.cos(a4),np.sin(a4)])

        p = p12+p23+p34
        '''*********** Student should fill in ***********'''
        return p
    

    
    # Jacobian matrix (until the end of the chain, i.e., primary endpoint)
    def Jacobian4(self):
        '''*********** Student should fill in ***********'''
        a1 = self.q[0]
        a2 = self.q[0] + self.q[1] #relative angle of 2rd link
        a3 = self.q[0]+self.q[1]+self.q[2] #relative angle of 3rd link
        a4 = self.q[0]+self.q[1]+self.q[2]+self.q[3] #relative angle of 4th link

        j11 = -self.l[0]*np.sin(a1) - self.l[1]*np.sin(a2) - self.l[2]*np.sin(a3) - self.l[3]*np.sin(a4)
        j12 = -self.l[1]*np.sin(a2) - self.l[2]*np.sin(a3) - self.l[3]*np.sin(a4)
        j13 = -self.l[2]*np.sin(a3) - self.l[3]*np.sin(a4)
        j14 = -self.l[3]*np.sin(a4)
        
        j21 = self.l[0]*np.cos(a1) + self.l[1]*np.cos(a2) + self.l[2]*np.cos(a3) + self.l[3]*np.cos(a4)
        j22 = self.l[1]*np.cos(a2) + self.l[2]*np.cos(a3) + self.l[3]*np.cos(a4)
        j23 = self.l[2]*np.cos(a3) + self.l[3]*np.cos(a4)
        j24 = self.l[3]*np.cos(a4)

        J  = np.array([[j11,j12,j13,j14],[j21,j22,j23,j24]])
        '''*********** Student should fill in ***********'''
        return J
    
    
    
    # inverse kinematics (until joint 2)
    def IK2(self, p):
        q = np.zeros([2])
        r = np.sqrt(p[0]**2+p[1]**2)
        q[1] = np.pi - math.acos((self.l[0]**2+self.l[1]**2-r**2)/(2*self.l[0]*self.l[1]))
        q[0] = math.atan2(p[1],p[0]) - math.acos((self.l[0]**2-self.l[1]**2+r**2)/(2*self.l[0]*r))
        
        return q
    
    
    
    # state change
    def state(self, q, dq):
        self.q = q
        self.dq = dq






'''SIMULATION'''

# SIMULATION PARAMETERS
dt = 0.01 # integration step time
dts = dt*1 # desired simulation step time (NOTE: it may not be achieved)
T = 3 # total simulation time



# ROBOT PARAMETERS
x0 = 0.0 # base x position
y0 = 0.0 # base y position
l1 = 0.3 # link 1 length
l2 = 0.3 # link 2 length
l3 = 0.3 # link 3 length
l4 = 0.3 # link 4 length
l = [l1, l2, l3, l4] # link length



# REFERENCE TRAJECTORY
ts = T/dt # trajectory size
xt = np.linspace(-2,2,int(ts))
yt1 = np.sqrt(1-(abs(xt)-1)**2)
yt2 = -3*np.sqrt(1-(abs(xt)/2)**0.5)

x = np.concatenate((xt, np.flip(xt,0)), axis=0)
y = np.concatenate((yt1, np.flip(yt2,0)), axis=0)

pr = np.array((x / 10 + 0.0, y / 10 + 0.45)) # reference endpoint trajectory
prn = np.array((x0,y0)) # secondary endpoint reference


'''*********** Student should fill in ***********'''
# PID CONTROLLER PARAMETERS
Kp = 30.0  # proportional gain
Ki =  1.0 # integral gain
Kd =  0.0 # derivative gain
Kpn =  150.0 # proportional gain for null-space control
Kin =  1.0 # integral gain for null-space control
Kdn =  0.0 # derivative gain for null-space control
'''*********** Student should fill in ***********'''
se = np.zeros([2]) # integrated error
pe = np.zeros([2]) # previous error
sen = np.zeros([2]) # integrated error for null-space control
pen = np.zeros([2]) # previous error for null-space control



# SIMULATOR
# initialise robot model class
model = robot_arm_2dof(l)

# initialise real-time plot with pygame
pygame.init() # start pygame
window = pygame.display.set_mode((800, 600)) # create a window (size in pixels)
window.fill((255,255,255)) # white background
xc, yc = window.get_rect().center # window center
pygame.display.set_caption('robot arm')

font = pygame.font.Font('freesansbold.ttf', 12) # printing text font and font size
text = font.render('robot arm', True, (0, 0, 0), (255, 255, 255)) # printing text object
textRect = text.get_rect()
textRect.topleft = (10, 10) # printing text position with respect to the top-left corner of the window

clock = pygame.time.Clock() # initialise clock
FPS = int(1/dts) # refresh rate

# initial conditions
t = 0.0 # time
q0 = model.IK2(pr[:,0]) # initial configuration
q = np.array([np.pi, -np.pi, q0[0], q0[1]]) # initial configuration
dq = np.array([0., 0., 0., 0.]) # joint velocity
model.state(q, dq) # update initial state
i = 0 # loop counter
state = [] # state vector

# scaling
window_scale = 400 # conversion from meters to pixels



# wait until the start button is pressed
run = True
while run:
    for event in pygame.event.get(): # interrupt function
        if event.type == pygame.KEYUP:
            if event.key == ord('e'): # enter the main loop after 'e' is pressed
                run = False



# MAIN LOOP
run = True
for i in range(len(x)):
    for event in pygame.event.get(): # interrupt function
        if event.type == pygame.QUIT: # force quit with closing the window
            run = False
        elif event.type == pygame.KEYUP:
            if event.key == ord('q'): # force quit with q button
                run = False
    
    # update individual link position
    x1 = l1*np.cos(q[0])
    y1 = l1*np.sin(q[0])
    x2 = x1+l2*np.cos(q[0]+q[1])
    y2 = y1+l2*np.sin(q[0]+q[1])
    x3 = x2+l3*np.cos(q[0]+q[1]+q[2])
    y3 = y2+l3*np.sin(q[0]+q[1]+q[2])
    x4 = x3+l4*np.cos(q[0]+q[1]+q[2]+q[3])
    y4 = y3+l4*np.sin(q[0]+q[1]+q[2]+q[3])
    
    # real-time plotting
    window.fill((255,255,255)) # clear window
    pygame.draw.circle(window, (0, 255, 0), (int(window_scale*pr[0,i])+xc,int(-window_scale*pr[1,i])+yc), 3) # draw reference position
    pygame.draw.lines(window, (0, 0, 255), False, [(window_scale*x0+xc,-window_scale*y0+yc), (window_scale*x1+xc,-window_scale*y1+yc), (window_scale*x2+xc,-window_scale*y2+yc), (window_scale*x3+xc,-window_scale*y3+yc), (window_scale*x4+xc,-window_scale*y4+yc)], 3) # draw links
    pygame.draw.circle(window, (0, 0, 0), (int(window_scale*x0)+xc,int(-window_scale*y0)+yc), 7) # draw shoulder / base
    pygame.draw.circle(window, (0, 0, 0), (int(window_scale*x1)+xc,int(-window_scale*y1)+yc), 7) # draw first elbow
    pygame.draw.circle(window, (0, 0, 0), (int(window_scale*x2)+xc,int(-window_scale*y2)+yc), 7) # draw second elbow
    pygame.draw.circle(window, (0, 0, 0), (int(window_scale*x3)+xc,int(-window_scale*y3)+yc), 7) # draw third elbow
    pygame.draw.circle(window, (255, 0, 0), (int(window_scale*x4)+xc,int(-window_scale*y4)+yc), 3) # draw hand / endpoint
    
    text = font.render("FPS = " + str( round( clock.get_fps() ) ), True, (0, 0, 0), (255, 255, 255))
    window.blit(text, textRect)
    
    pygame.display.flip() # update display
        


    '''*********** Student should fill in ***********'''
    p = model.FK4()
    #END POINT CONTROL
    e = pr[:,i]-p
    #P
    P = Kp*e
    #I
    se += e*dt
    I = Ki*se
    #D
    D = Kd*(e-pe)/dt
    pe = e
    dx4 = P+I+D

    J4 = model.Jacobian4()
    lambda_ = 0.002
    # JJT because #joints > #End point DoF (long matrix 2,4)
    JJT4 = J4@J4.T
    JJT4_lambda = JJT4 + lambda_ * np.eye(JJT4.shape[0])
    J4inv = J4.T@np.linalg.inv(JJT4_lambda)
    #End point control joint velocties
    dq = J4inv@dx4

    #NULL SPACE CONTROL
    pn = model.FK2()
    en = prn -pn
    #P
    Pn = Kpn*en
    #I
    sen += en*dt
    In = Kin*sen
    #D
    Dn = Kdn*(en-pen)/dt
    pen = en
    dxn = Pn+In+Dn
    # Jacobian of elbow
    Jn = model.Jacobian2()
    lambda_n = 0.002
    JJTn = Jn@Jn.T
    JJTn_lambda = JJTn + lambda_n * np.eye(JJTn.shape[0])
    Jninv = Jn.T@np.linalg.inv(JJTn_lambda)
    # Null space control contribution
    dqn = Jninv@dxn
    dqn = np.pad(dqn, (0, 2), mode='constant')
    JpJ = J4inv@J4
    null = (np.eye(JpJ.shape[0]) -JpJ)@dqn
    # final joint velocities
    dq = dq + null
    '''*********** Student should fill in ***********'''



    # log states for analysis
    state.append([t, q[0], q[1], q[2], q[3], dq[0], dq[1], dq[2], dq[3], p[0], p[1]])
    
    # get joint angles by integration
    q += dq*dt
    t += dt
    
    # increase loop counter
    i = i + 1
        
    # try to keep it real time with the desired step time
    clock.tick(FPS)
    
    if i >= len(x):
        run = False
    if run == False:
        break

pygame.quit() # stop pygame












'''ANALYSIS'''

state = np.array(state)


plt.figure(1)
plt.subplot(211)
plt.title("JOINT SPACE BEHAVIOUR")
plt.plot(state[:,0],state[:,4],"b",label="shoulder")
plt.plot(state[:,0],state[:,5],"r",label="elbow1")
plt.plot(state[:,0],state[:,6],"g",label="elbow2")
plt.plot(state[:,0],state[:,7],"m",label="elbow3")
plt.legend()
plt.ylabel("dq [rad/s]")

plt.subplot(212)
plt.plot(state[:,0],state[:,1],"b",label="shoulder")
plt.plot(state[:,0],state[:,2],"r",label="elbow1")
plt.plot(state[:,0],state[:,3],"g",label="elbow2")
plt.plot(state[:,0],state[:,4],"m",label="elbow3")
plt.legend()
plt.ylabel("q [rad]")
plt.xlabel("t [s]")

plt.tight_layout()




plt.figure(2)
plt.title("ENDPOINT SPACE BEHAVIOUR")
plt.plot(0,0,"ok",label="shoulder")
plt.plot(state[:,9],state[:,10],label="trajectory")
plt.plot(pr[0], pr[1], 'b--', label="reference trajectory")
plt.plot(state[0,9],state[0,10],"xg",label="start point")
plt.plot(state[-4,9],state[-4,10],"+r",label="end point")
plt.axis('equal')
plt.xlabel("x [m]")
plt.ylabel("y [m]")
plt.legend()

plt.tight_layout()
plt.show()




