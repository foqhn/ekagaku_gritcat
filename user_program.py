img = None
mask = None
cx = None
cy = None
r = None


while True:
  img = robot.camera()
  mask = vision.createMask(img, 'hsv', [0, 0.4, 0.3], [0.2, 1, 1])
  cx = vision.largest_region(mask)['Centroid'][0]
  cy = vision.largest_region(mask)['Centroid'][1]
  r = vision.largest_region(mask)
  if r['Area'] >= 10:
    img = vision.insertMarker(img, (cx, cy), 'green')
  if r['Area'] < 10 or r['Area'] > 3000:
    robot.move(0, 0)
    print('stop')
  elif cx < vision.width(img) / 2 - 30:
    robot.move((-30), 30)
    print('left')
  elif cx > vision.width(img) / 2 + 30:
    robot.move(30, (-30))
    print('right')
  else:
    robot.move(30, 30)
    print('move foward')
  vision.imshow(img)
  robot.sleep(0.05)
