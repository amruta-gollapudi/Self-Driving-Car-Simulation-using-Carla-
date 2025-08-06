import carla
# import time
import cv2
import numpy as np
import math
# import sys
from agents.navigation.global_route_planner import GlobalRoutePlanner
import cv2 as cv 
import random
import numpy as np
import lane3

KNOWN_DISTANCE = 40 
PERSON_WIDTH = 16 
MOBILE_WIDTH = 3.0 
CAR_WIDTH = 5
BUS_WIDTH = 40
TRUCK_WIDTH = 40
BICYCLE_WIDTH = 20

CONFIDENCE_THRESHOLD = 0.4
NMS_THRESHOLD = 0.3

COLORS = [(255,0,0),(255,0,255),(0, 255, 255), (255, 255, 0), (0, 255, 0), (255, 0, 0)]
GREEN =(0,255,0)
BLACK =(0,0,0)
FONTS = cv.FONT_HERSHEY_COMPLEX

class_names = []
with open("classes.txt", "r") as f:
    class_names = [cname.strip() for cname in f.readlines()]

yoloNet = cv.dnn.readNet('yolov4-tiny.weights', 'yolov4-tiny.cfg')

yoloNet.setPreferableBackend(cv.dnn.DNN_BACKEND_CUDA)
yoloNet.setPreferableTarget(cv.dnn.DNN_TARGET_CUDA_FP16)

model = cv.dnn_DetectionModel(yoloNet)
model.setInputParams(size=(416, 416), scale=1/255, swapRB=True)


def object_detector(image):
    classes, scores, boxes = model.detect(image, CONFIDENCE_THRESHOLD, NMS_THRESHOLD)
    data_list =[]
    # print(classes)
    for (classid, score, box) in zip(classes, scores, boxes):
        color = COLORS[classid % len(COLORS)]
        label = "%s : %f" % (class_names[classid], score) 
        
        cv.rectangle(image, box, color, 2)
        cv.putText(image, label, (box[0], box[1]-14), FONTS, 0.5, color, 2)
        
        data_list.append([class_names[classid], box[2], (box[0], box[1]-2)])

    return data_list

def focal_length_finder (measured_distance, real_width, width_in_rf):
    focal_length = (width_in_rf * measured_distance) / real_width

    return focal_length

def distance_finder(focal_length, real_object_width, width_in_frmae):
    distance = (real_object_width * focal_length) / width_in_frmae
    return distance

ref_person = cv.imread('image14.png')
ref_car = cv.imread('car2.png')
ref_bus = cv.imread('bus.png')
ref_truck = cv.imread('truck.png')
ref_bicycle = cv.imread('bicycle.png')

car_data = object_detector(ref_car)
car_width_in_rf = car_data[0][1]

person_data = object_detector(ref_person)
person_width_in_rf = person_data[0][1]

bus_data = object_detector(ref_bus)
bus_width_in_rf = bus_data[0][1]

truck_data = object_detector(ref_truck)
truck_width_in_rf = truck_data[0][1]

bicycle_data = object_detector(ref_bicycle)
bicycle_width_in_rf = bicycle_data[0][1]

focal_person = focal_length_finder(KNOWN_DISTANCE, PERSON_WIDTH, person_width_in_rf)
focal_car = focal_length_finder(KNOWN_DISTANCE, CAR_WIDTH, car_width_in_rf)
focal_bus = focal_length_finder(KNOWN_DISTANCE, BUS_WIDTH, bus_width_in_rf)
focal_truck = focal_length_finder(KNOWN_DISTANCE, TRUCK_WIDTH, truck_width_in_rf)
focal_bicycle = focal_length_finder(KNOWN_DISTANCE, BICYCLE_WIDTH, bicycle_width_in_rf)

client = carla.Client('localhost', 2000)

PREFERRED_SPEED = 45
SPEED_THRESHOLD = 2
MAX_STEER_DEGREES = 40
CAMERA_POS_Z = 1
CAMERA_POS_X = 2
x = y = 0
distance = 0

font = cv2.FONT_HERSHEY_SIMPLEX
org = (30, 30) 
org2 = (30, 50) 
org3 = (30, 70) 
org4 = (30, 90) 
org3 = (30, 110)
fontScale = 0.5
color = (255, 255, 255)
thickness = 1

def maintain_speed(s , r):
    if s >= PREFERRED_SPEED:
        return 0.5
    elif r < -4 or r > 3:
        return 0.4
    else:
        return 0.4

def angle_between(v1, v2):
    return math.degrees(np.arctan2(v1[1], v1[0]) - np.arctan2(v2[1], v2[0]))

def get_angle(car,wp):
    vehicle_pos = car.get_transform()
    car_x = vehicle_pos.location.x
    car_y = vehicle_pos.location.y
    wp_x = wp.transform.location.x
    wp_y = wp.transform.location.y

    x = (wp_x - car_x)/((wp_y - car_y)**2 + (wp_x - car_x)**2)**0.5
    y = (wp_y - car_y)/((wp_y - car_y)**2 + (wp_x - car_x)**2)**0.5

    car_vector = vehicle_pos.get_forward_vector()
    degrees = angle_between((x,y),(car_vector.x,car_vector.y))

    return degrees

world = client.get_world()
spawn_points = world.get_map().get_spawn_points()
bp_lib = world.get_blueprint_library()
vehicle_bp = bp_lib.find('vehicle.lincoln.mkz_2020')

start_point = spawn_points[0]
vehicle = world.try_spawn_actor(vehicle_bp, start_point)

for i in range(100):
    vehicle_bp = random.choice(bp_lib.filter('*mini*'))
    npc = world.try_spawn_actor(vehicle_bp,random.choice(spawn_points))
    # walk_pedestrian(npc)
for v in world.get_actors().filter('*vehicle*'):
    v.set_autopilot(True) 
vehicle.set_autopilot(False)

point_a = start_point.location
sampling_resolution = 1
grp = GlobalRoutePlanner(world.get_map(), sampling_resolution)
distance = 0
for loc in spawn_points: 
    cur_route = grp.trace_route(point_a, loc.location)
    if len(cur_route)>distance:
        distance = len(cur_route)
        route = cur_route
for waypoint in route:
    world.debug.draw_string(waypoint[0].transform.location, '^', draw_shadow=False,
        color=carla.Color(r=0, g=0, b=255), life_time=30.0,
        persistent_lines=True)

camera_bp = world.get_blueprint_library().find('sensor.camera.rgb')
camera_bp.set_attribute('image_size_x', '640')
camera_bp.set_attribute('image_size_y', '360')

camera_init_trans = carla.Transform(carla.Location(z=CAMERA_POS_Z,x=CAMERA_POS_X))
camera = world.spawn_actor(camera_bp,camera_init_trans,attach_to=vehicle)

def camera_callback(image,data_dict):
    data_dict['image'] = np.reshape(np.copy(image.raw_data),(image.height,image.width,4))

image_w = camera_bp.get_attribute('image_size_x').as_int()
image_h = camera_bp.get_attribute('image_size_y').as_int()

camera_data = {'image': np.zeros((image_h,image_w,4))}
camera.listen(lambda image: camera_callback(image,camera_data))

# cv2.namedWindow('RGB Camera',cv2.WINDOW_AUTOSIZE)
# cv2.imshow('RGB Camera',camera_data['image'])

quit = False
curr_wp = 5
predicted_angle = 0
brk = 0
while curr_wp<len(route)-1:
    world.tick()
    if cv2.waitKey(1) == ord('q'):
        quit = True
        vehicle.apply_control(carla.VehicleControl(throttle=0,steer=0,brake=1))
        vehicle.destroy()
        break
    image = camera_data['image']
    
    while curr_wp<len(route) and vehicle.get_transform().location.distance(route[curr_wp][0].transform.location)<5:
        curr_wp +=1
    
    predicted_angle = get_angle(vehicle,route[curr_wp][0])
    image = cv2.putText(image, 'Steering angle: '+str(round(predicted_angle,3)), org, font, fontScale, color, thickness, cv2.LINE_AA)
    v = vehicle.get_velocity()

    speed = round(1.8 * math.sqrt(v.x**2 + v.y**2 + v.z**2),0)
    image = cv2.putText(image, 'Speed: '+str(int(speed)), org2, font, fontScale, color, thickness, cv2.LINE_AA)
    image = cv2.putText(image, 'Next wp: '+str(curr_wp), org3, font, fontScale, color, thickness, cv2.LINE_AA)


    

    temp_image = cv2.convertScaleAbs(camera_data['image'])
    frame = cv2.cvtColor(temp_image, cv2.COLOR_RGBA2RGB)
    data = object_detector(frame)
    frame = lane3.process_frame(frame)

    estimated_throttle = maintain_speed(speed , predicted_angle)

    if predicted_angle<-300:
        predicted_angle = predicted_angle+360
    elif predicted_angle > 300:
        predicted_angle = predicted_angle-360
    steer_input = predicted_angle
    if predicted_angle<-MAX_STEER_DEGREES:
        steer_input = -MAX_STEER_DEGREES
    elif predicted_angle>MAX_STEER_DEGREES:
        steer_input = MAX_STEER_DEGREES
    steer_input = steer_input/75
    

    for d in data:
        # print(d)
        

        if d[0] =='person':
            distance = distance_finder(focal_person, PERSON_WIDTH, d[1])
            x, y = d[2]
            if distance < 300:
                estimated_throttle = 0 
                brk=1 
                # steer_input = 0
            elif distance < 2000:
                estimated_throttle = 0.4
                brk = 0

        elif d[0] =='car':
            distance = distance_finder(focal_car, CAR_WIDTH, d[1])
            x, y = d[2]
            print(distance,"::",x,"::",y)
            if x>90 and x<510:
                if distance < 600:
                    estimated_throttle = 0 
                    brk=1 
                    vehicle.apply_control(carla.VehicleControl(throttle = estimated_throttle , steer=steer_input , brake=brk))
                elif distance < 1900:
                    estimated_throttle = 0.3
                    brk = 0
            else:
                estimated_throttle = 0.4
                brk=0

        # elif d[0] =='bus':
        #     distance = distance_finder(focal_bus, CAR_WIDTH, d[1])
        #     x, y = d[2]
        #     if distance < 270:
        #         estimated_throttle = 0
        #         brk=1
        #         steer_input = 0
        #     elif distance < 600:
        #         estimated_throttle = 0.5
        #         brk = 0
        elif d[0] =='truck':
            distance = distance_finder(focal_truck, CAR_WIDTH, d[1])
            x, y = d[2]
            if x>170 and x<500:
                if distance < 200:
                    estimated_throttle = 0
                    brk = 1
                elif distance < 600:
                    estimated_throttle = 0.4
                    brk = 0
            else:
                estimated_throttle = 0.4
                brk=0
        # elif d[0] =='bicycle':
        #     distance = distance_finder(focal_bicycle, CAR_WIDTH, d[1])
        #     x, y = d[2]
        #     if distance < 600:
        #         estimated_throttle = 0
        #         brk=1
        #         steer_input = 0
        #     elif distance < 700:
        #         estimated_throttle = 0.5
        #         brk = 0

        else:
           estimated_throttle = 0.4
           brk=0
        


        cv.rectangle(frame, (x, y-3), (x+150, y+23),BLACK,-1 )
        cv.putText(frame, f'Dis: {round(distance,2)} inch', (x+5,y+13), FONTS, 0.48, GREEN, 2)  

    vehicle.apply_control(carla.VehicleControl(throttle = estimated_throttle , steer=steer_input , brake=brk))

    cv.imshow('frame',frame)

cv2.destroyAllWindows()
camera.stop()
for sensor in world.get_actors().filter('*sensor*'):
    sensor.destroy()
for actor in world.get_actors().filter('*vehicle*'):
    actor.destroy()
for actor in world.get_actors().filter('*.pedestrian.*'):
    actor.destroy()

