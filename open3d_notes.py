import numpy as np
import open3d as o3d
import copy
import matplotlib.image as mpimg
import sqlite3
import math

# pcd = o3d.io.read_point_cloud(r"E:\3Ddata\point cloud\road_cut.txt",format="xyz")
# pcd1 = o3d.io.read_triangle_mesh(r"E:\3Ddata\mesh\bun_zipper.ply")
# o3d.visualization.draw_geometries([pcd])
# pcd1.compute_vertex_normals()
# pcdmesh = pcd1.sample_points_poisson_disk(5000)
# o3d.visualization.draw_geometries([pcdmesh], point_show_normal = True)

'''
print("Load a ply point cloud, print it, and render it") #导入点云并显示
ply_point_cloud = o3d.data.PLYPointCloud()
pcd = o3d.io.read_point_cloud(ply_point_cloud.path)
print(pcd)
print(np.asarray(pcd.points))
o3d.visualization.draw_geometries([pcd],
                                  zoom=0.3412,
                                  front=[0.4257, -0.2125, -0.8795],
                                  lookat=[2.6172, 2.0475, 1.532],
                                  up=[-0.0694, -0.9768, 0.2024])

print("Downsample the point cloud with a voxel of 0.05") #下采样
downpcd = pcd.voxel_down_sample(voxel_size=0.05)
o3d.visualization.draw_geometries([downpcd],
                                  zoom=0.3412,
                                  front=[0.4257, -0.2125, -0.8795],
                                  lookat=[2.6172, 2.0475, 1.532],
                                  up=[-0.0694, -0.9768, 0.2024])

print("Recompute the normal of the downsampled point cloud") #利用点云估计法线向量
downpcd.estimate_normals(
    search_param=o3d.geometry.KDTreeSearchParamHybrid(radius=0.1, max_nn=30))
o3d.visualization.draw_geometries([downpcd],
                                  zoom=0.3412,
                                  front=[0.4257, -0.2125, -0.8795],
                                  lookat=[2.6172, 2.0475, 1.532],
                                  up=[-0.0694, -0.9768, 0.2024],
                                  point_show_normal=True)
print("Print the normal vectors of the first 10 points") #将法线向量放入numpy
print(np.asarray(downpcd.normals)[:10, :])

print("Load a polygon volume and use it to crop the original point cloud") #点云裁剪
demo_crop_data = o3d.data.DemoCropPointCloud()
pcd = o3d.io.read_point_cloud(demo_crop_data.point_cloud_path)
vol = o3d.visualization.read_selection_polygon_volume(demo_crop_data.cropped_json_path)
chair = vol.crop_point_cloud(pcd)
o3d.visualization.draw_geometries([chair],
                                  zoom=0.7,
                                  front=[0.5439, -0.2333, -0.8060],
                                  lookat=[2.4615, 2.1331, 1.338],
                                  up=[-0.1781, -0.9708, 0.1608])

print("Paint chair") #点云着色
chair.paint_uniform_color([1, 0, 0.7])
o3d.visualization.draw_geometries([chair],
                                  zoom=0.7,
                                  front=[0.5439, -0.2333, -0.8060],
                                  lookat=[2.4615, 2.1331, 1.338],
                                  up=[-0.1781, -0.9708, 0.1608])

dists = pcd.compute_point_cloud_distance(chair) #点云距离计算
dists = np.asarray(dists)
ind = np.where(dists > 0.01)[0]
pcd_without_chair = pcd.select_by_index(ind)
o3d.visualization.draw_geometries([pcd_without_chair],
                                  zoom=0.3412,
                                  front=[0.4257, -0.2125, -0.8795],
                                  lookat=[2.6172, 2.0475, 1.532],
                                  up=[-0.0694, -0.9768, 0.2024])

aabb = chair.get_axis_aligned_bounding_box() #点云边界框
aabb.color = (1, 0, 0)
obb = chair.get_oriented_bounding_box()
obb.color = (0, 1, 0)
o3d.visualization.draw_geometries([chair, aabb, obb],
                                  zoom=0.7,
                                  front=[0.5439, -0.2333, -0.8060],
                                  lookat=[2.4615, 2.1331, 1.338],
                                  up=[-0.1781, -0.9708, 0.1608])

bunny = o3d.data.BunnyMesh() #凸包
mesh = o3d.io.read_triangle_mesh(bunny.path)
mesh.compute_vertex_normals()
pcl = mesh.sample_points_poisson_disk(number_of_points=2000)
hull, _ = pcl.compute_convex_hull()
hull_ls = o3d.geometry.LineSet.create_from_triangle_mesh(hull)
hull_ls.paint_uniform_color((1, 0, 0))
o3d.visualization.draw_geometries([pcl, hull_ls])

#mesh相关技术***
print("Testing mesh in Open3D...") #mesh读入
armadillo_mesh = o3d.data.ArmadilloMesh()
mesh = o3d.io.read_triangle_mesh(armadillo_mesh.path)
o3d.visualization.draw_geometries([mesh])
knot_mesh = o3d.data.KnotMesh()
mesh = o3d.io.read_triangle_mesh(knot_mesh.path)
print(mesh)
print('Vertices:')
print(np.asarray(mesh.vertices))
print('Triangles:')
print(np.asarray(mesh.triangles))

print("Computing normal and rendering it.") #表面法线估计
mesh.compute_vertex_normals()
print(np.asarray(mesh.triangle_normals))
o3d.visualization.draw_geometries([mesh])

print("We make a partial mesh of only the first half triangles.") #通过numpy剪裁mesh并着色
mesh1 = copy.deepcopy(mesh)
mesh1.triangles = o3d.utility.Vector3iVector(
    np.asarray(mesh1.triangles)[:len(mesh1.triangles) // 2, :])
mesh1.triangle_normals = o3d.utility.Vector3dVector(
    np.asarray(mesh1.triangle_normals)[:len(mesh1.triangle_normals) // 2, :])
print(mesh1.triangles)
#其中o3d.utility.Vector3iVector和o3d.utility.Vector3dVector是opend3d的3d向量数据结构。
#o3d.utility.Vector3iVector和o3d.utility.Vector3dVector将numpy矩阵转换成open3d中的3d矩阵。
#其中3代表的是数据维度为3，即输入为[n,3]。i和d代表数据类型，Vector3iVector要求输入是numpy.int32数据类型，Vector3dVecto要求输入是numpy.float64数据类型。
mesh1.paint_uniform_color([1, 0.706, 0]) #着色
o3d.visualization.draw_geometries([mesh1])

#mesh 过滤
print('create noisy mesh')
knot_mesh = o3d.data.KnotMesh()
mesh_in = o3d.io.read_triangle_mesh(knot_mesh.path)
vertices = np.asarray(mesh_in.vertices)
noise = 5
vertices += np.random.uniform(0, noise, size=vertices.shape)
mesh_in.vertices = o3d.utility.Vector3dVector(vertices)
mesh_in.compute_vertex_normals()
o3d.visualization.draw_geometries([mesh_in])
#平均过滤器
print('filter with average with 1 iteration')
mesh_out = mesh_in.filter_smooth_simple(number_of_iterations=1)
mesh_out.compute_vertex_normals()
o3d.visualization.draw_geometries([mesh_out])
print('filter with average with 5 iterations')
mesh_out = mesh_in.filter_smooth_simple(number_of_iterations=5)
mesh_out.compute_vertex_normals()
o3d.visualization.draw_geometries([mesh_out])
#拉普拉斯过滤器
print('filter with Laplacian with 10 iterations')
mesh_out = mesh_in.filter_smooth_laplacian(number_of_iterations=10)
mesh_out.compute_vertex_normals()
o3d.visualization.draw_geometries([mesh_out])
print('filter with Laplacian with 50 iterations')
mesh_out = mesh_in.filter_smooth_laplacian(number_of_iterations=50)
mesh_out.compute_vertex_normals()
o3d.visualization.draw_geometries([mesh_out])
#Taubin过滤器
print('filter with Taubin with 10 iterations')
mesh_out = mesh_in.filter_smooth_taubin(number_of_iterations=10)
mesh_out.compute_vertex_normals()
o3d.visualization.draw_geometries([mesh_out])
print('filter with Taubin with 100 iterations')
mesh_out = mesh_in.filter_smooth_taubin(number_of_iterations=100)
mesh_out.compute_vertex_normals()
o3d.visualization.draw_geometries([mesh_out])

#从mesh表面进行点云采样
mesh = o3d.geometry.TriangleMesh.create_sphere()
mesh.compute_vertex_normals()
o3d.visualization.draw_geometries([mesh])
pcd = mesh.sample_points_uniformly(number_of_points=500)
o3d.visualization.draw_geometries([pcd])

bunny = o3d.data.BunnyMesh()
mesh = o3d.io.read_triangle_mesh(bunny.path)
mesh.compute_vertex_normals()
o3d.visualization.draw_geometries([mesh])
pcd = mesh.sample_points_uniformly(number_of_points=500)
o3d.visualization.draw_geometries([pcd])
#泊松采样
pcd = mesh.sample_points_poisson_disk(number_of_points=500, init_factor=5)
o3d.visualization.draw_geometries([pcd])
pcd = mesh.sample_points_uniformly(number_of_points=2500)
pcd = mesh.sample_points_poisson_disk(number_of_points=500, pcl=pcd)
o3d.visualization.draw_geometries([pcd])

#KD树***
print("Load a point cloud and paint it gray.")
sample_pcd_data = o3d.data.PCDPointCloud()
pcd = o3d.io.read_point_cloud(sample_pcd_data.path)
pcd.paint_uniform_color([0.5, 0.5, 0.5])
pcd_tree = o3d.geometry.KDTreeFlann(pcd)

pcd.colors[1500] = [1, 0, 0] #选择第 1501 个（数组为 0 索引）点作为锚点并将其涂成红色。
print("Find its 200 nearest neighbors, and paint them blue.")#返回锚点的 k 个最近邻的索引列表。这些相邻点涂有蓝色
[k, idx, _] = pcd_tree.search_knn_vector_3d(pcd.points[1500], 100)
np.asarray(pcd.colors)[idx[1:], :] = [0, 0, 1]
#o3d.visualization.draw_geometries([pcd])

print("Find its neighbors with distance less than 0.2, and paint them green.")#查询到锚点的距离小于给定半径的所有点。我们用绿色绘制这些点。
[k, idx, _] = pcd_tree.search_radius_vector_3d(pcd.points[1500], 0.5)
np.asarray(pcd.colors)[idx[1:], :] = [0, 1, 0]
#o3d.visualization.draw_geometries([pcd])

# mesh拷贝、旋转
mesh = o3d.io.read_triangle_mesh(r"E:\3Ddata\mesh\doll.ply")
mesh_r = copy.deepcopy(mesh)
R = mesh.get_rotation_matrix_from_xyz((np.pi, 0, 0))
mesh_r.rotate(R, center=(0, 0, 0))
o3d.visualization.draw_geometries([mesh, mesh_r])
'''
# 读点云存入sqlite并进行查询
pcd = o3d.io.read_point_cloud(r"E:\3Ddata\point cloud\road.txt",format="XYZRGB")
#downpcd = pcd.voxel_down_sample(voxel_size=0.01)#点云抽稀(体素下采样)
#o3d.visualization.draw_geometries([downpcd])
np_pntXYZ = np.asarray(pcd.points) #读点云到numpy
np_pntColor = np.asarray(pcd.colors)
np_pnt = np.hstack((np_pntXYZ,np_pntColor))#在点坐标后面加上RGB值
print("共读入点数：" + str(np_pntXYZ.shape[0]))
np_pointID = np.arange(1,np_pntXYZ.shape[0]+1,1) #生成一列点号ID
np_pnt = np.hstack((np_pointID.reshape(1,-1).T,np_pnt))#将点号列并入坐标数组np_pnt
#print(np_pnt[1])

conn = sqlite3.connect(r'E:\安徽\高\程序开发\python dev\road.db')
c = conn.cursor()
c.execute("DROP TABLE tbl_Points")
c.execute("DROP TABLE tbl_Components")
c.execute("DROP TABLE tbl_ComponentsWithPoints")
#建立点云表
c.execute('''CREATE TABLE IF NOT EXISTS tbl_Points
       (ID_pnt INTEGER PRIMARY KEY NOT NULL,
       X           REAL    NOT NULL,
       Y           REAL    NOT NULL,
       Z           REAL    NOT NULL,
       R           REAL    ,
       G           REAL    ,
       B           REAL    );''')

#建立部件表
c.execute('''CREATE TABLE IF NOT EXISTS tbl_Components
       (ID_cmpt INTEGER PRIMARY KEY NOT NULL,
       name_cmpt       TEXT,
       X_ShapeCenter   REAL,
       Y_ShapeCenter   REAL,
       Z_ShapeCenter   REAL,
       color_RGB       TEXT);''')
        
#建立部件与点对应表
c.execute('''CREATE TABLE IF NOT EXISTS tbl_ComponentsWithPoints
       (ID_cmpt INTEGER NOT NULL,
       ID_pnt   INTEGER);''')

print ("数据表创建成功")
conn.commit()

c.execute("DELETE FROM tbl_Points")#先删除所有记录，避免在表中重复记录
c.execute("DELETE FROM tbl_Components")#先删除所有记录，避免在表中重复记录
c.execute("DELETE FROM tbl_ComponentsWithPoints")#先删除所有记录，避免在表中重复记录
conn.commit()

'''
for row in range(np_pnt.shape[0]):#方法一：逐点插入
    c.execute("INSERT INTO tbl_Points (ID_pnt,X,Y,Z) \
        VALUES (" + str(row) + " , " + str(np_pnt[row,0]) + " , " + str(np_pnt[row,1]) + " , " + str(np_pnt[row,2]) + ")")
conn.commit()
'''
c.executemany("INSERT INTO tbl_Points(ID_pnt,X,Y,Z,R,G,B) VALUES (?,?,?,?,?,?,?)",map(tuple,np_pnt.tolist())) #方法二：一次性插入所有点
conn.commit()
print ("点云数据导入数据库成功")

#新建一个部件记录
c.execute("INSERT INTO tbl_Components(ID_cmpt,name_cmpt,color_RGB) VALUES (0 ,'部件1','0.89,0,0.5')")
conn.commit()
print ("成功生成一个新部件")

#测试查询点
cursor = c.execute("SELECT ID_pnt,X,Y,Z,R,G,B from tbl_Points WHERE ID_pnt BETWEEN 1 AND 900000")
np_selectpnt = np.asarray(cursor.fetchall())
#print(np_selectpnt[:,1:7])
print ("数据查询导入numpy成功")

#将查询的点反送入o3d
pcd_selected = o3d.geometry.PointCloud()
pcd_selected.points = o3d.utility.Vector3dVector(np_selectpnt[:,1:4])#将不含点号的选择点坐标导入pcd
#pcd_selected.normals = o3d.utility.Vector3dVector(nxnynz)#法线
pcd_selected.colors = o3d.utility.Vector3dVector(np_selectpnt[:,4:7])#选择点的原本RGB
#pcd_selected.paint_uniform_color([1, 0, 0])#将选择的点重新着红色

vis = o3d.visualization.VisualizerWithEditing()
vis.create_window("选择一个点,以此点的颜色进行过滤")
vis.add_geometry(pcd_selected)
vis.run() 
vis.destroy_window()
pick_p = vis.get_picked_points()
#print("选择的是第 " + str(pick_p[0]) + " 个点")
#print("选择的点号为：" + str(np_selectpnt[pick_p][0,0]))#该点号是数据库中的点号
print("选择的第一个点颜色为：" + str(np_selectpnt[pick_p[0],4:]))

#在数据库中按颜色进行点云过滤选择
cursor = c.execute("SELECT ID_pnt,X,Y,Z,R,G,B from tbl_Points \
                   WHERE R>" + str(np_selectpnt[pick_p[0],4]) + 
                   " AND G>" + str(np_selectpnt[pick_p[0],5]) +
                   " AND B>" + str(np_selectpnt[pick_p[0],6]) )
np_selectByColor = np.asarray(cursor.fetchall())
pcd_selectedByColor = o3d.geometry.PointCloud()
pcd_selectedByColor.points = o3d.utility.Vector3dVector(np_selectByColor[:,1:4])
pcd_selectedByColor.colors = o3d.utility.Vector3dVector(np_selectByColor[:,4:7])

coorFrame = o3d.geometry.TriangleMesh.create_coordinate_frame(size=20.0, origin = np_selectpnt[pick_p[0],1:4])#绘坐标轴
o3d.visualization.draw_geometries([pcd_selectedByColor,coorFrame],"按颜色过滤后的点云")

'''
#在界面上选择点并将这些点关联在某个部件（部件1为例），记录在数据库表tbl_componentsWithPoints
if len(pick_p)>0:
    for i in pick_p:
        c.execute("INSERT INTO tbl_ComponentsWithPoints(ID_cmpt,ID_pnt) VALUES (0," + str(np_selectpnt[i,0]) + ")" )    
    conn.commit()
    cursor = c.execute("SELECT name_cmpt,color_RGB from tbl_Components WHERE ID_cmpt=0")#查询该部件的名称和颜色
    result=cursor.fetchone()
    #将该部建的点变为数据库中指定的颜色
    np.asarray(pcd_selected.colors)[pick_p[0:], :] = [float(result[1].split(",")[0]), float(result[1].split(",")[1]), float(result[1].split(",")[2])]
    print ("成功更新一个部件")
'''
conn.close()

#利用KD树进行最近点查询***

#查询在屏幕上选择点的相邻点
pcd_tree = o3d.geometry.KDTreeFlann(pcd_selected)
id_pickedpnt = int(np_selectpnt[pick_p][0,0])
pcd_selected.colors[id_pickedpnt] = [1, 0, 0] #将在屏幕上选择的点作为锚点并将其涂成红色。
[k, idx, _] = pcd_tree.search_knn_vector_3d(pcd_selected.points[id_pickedpnt], 10)#返回锚点的 k 个最近邻的索引列表。这些相邻点涂有蓝色
np.asarray(pcd_selected.colors)[idx[1:], :] = [0, 0, 1]
o3d.visualization.draw_geometries([pcd_selected])
[k, idx, _] = pcd_tree.search_radius_vector_3d(pcd_selected.points[id_pickedpnt], 0.5)#查询到锚点的距离小于给定半径的所有点。我们用绿色绘制这些点。
np.asarray(pcd_selected.colors)[idx[1:], :] = [0, 1, 0]
o3d.visualization.draw_geometries([pcd_selected])
'''
#查询指定坐标位置的相邻点
newpntXYZ = [[-142.6,-168.7,10.9]]#将该坐标作为一个新点加到点云中
newpntRGB = [[0,0,1]]#将在屏幕上指定坐标的点作为锚点并将其涂成蓝色。
pcd_selected.points = o3d.utility.Vector3dVector(np.vstack(((np.asarray(pcd_selected.points),newpntXYZ))))
pcd_selected.colors = o3d.utility.Vector3dVector(np.vstack(((np.asarray(pcd_selected.colors),newpntRGB))))

pcd_tree = o3d.geometry.KDTreeFlann(pcd_selected)
id_pickedpnt = np.asarray(pcd_selected.points).shape[0]-1
#pcd_selected.colors[id_pickedpnt] = [0, 0, 1] #将在屏幕上指定坐标的点作为锚点并将其涂成蓝色。
[k, idx, _] = pcd_tree.search_radius_vector_3d(pcd_selected.points[id_pickedpnt], 0.5)#查询到锚点的距离小于给定半径的所有点，用绿色绘制这些点。
[k2, idx2, _] = pcd_tree.search_hybrid_vector_3d(pcd_selected.points[id_pickedpnt], 0.5,10)#指定半径为0.5范围内的10个点，用红色标记。
np.asarray(pcd_selected.colors)[idx[1:], :] = [0, 1, 0]
np.asarray(pcd_selected.colors)[idx2[1:], :] = [1, 0, 0]
print("半径0.5范围内共有 " + str(k) + " 个点")
o3d.visualization.draw_geometries([pcd_selected],"按指定坐标位置获得的最近点")
'''
'''
#利用两个点的坐标计算方位角（右手坐标系，非测量坐标系）
def getAzimuth(np_points):
    delt_x = np_points[1,0] - np_points[0,0]
    delt_y = np_points[1,1] - np_points[0,1]
    if delt_x > 0 and delt_y > 0: #第一象限
        azimuth = math.atan(delt_x/delt_y)
    elif delt_x > 0 and delt_y < 0: #第二象限
        azimuth = math.pi + math.atan(delt_x/delt_y)
    elif delt_x < 0 and delt_y < 0: #第三象限
        azimuth = math.pi + math.atan(delt_x/delt_y)    
    elif delt_x < 0 and delt_y > 0: #第四象限
        azimuth = math.pi*2 + math.atan(delt_x/delt_y)
    elif delt_x == 0 and delt_y > 0:
        azimuth = 0
    elif delt_y == 0 and delt_x > 0:
        azimuth = math.pi*0.5
    elif delt_x == 0 and delt_y < 0:
        azimuth = math.pi
    elif delt_y == 0 and delt_x < 0:
        azimuth = math.pi*1.5
    return azimuth     

#计算两点之间的水平距离
def getDist(np_points):
    delt_x = np_points[1,0] - np_points[0,0]
    delt_y = np_points[1,1] - np_points[0,1]
    dist = math.sqrt(delt_x * delt_x + delt_y * delt_y)
    return dist

#计算沿指定线路指定距离的点的坐标（坐标正算，非测绘坐标系）
#np_StartAndEndPnt:直线起点与终点坐标(2*2);segDist:点间距
def getCoordFromLine(np_StartAndEndPnt,segDist):
    lineAzimuth = getAzimuth(np_StartAndEndPnt) #计算方位角
    lineDist = getDist(np_StartAndEndPnt) #计算该线长度
    numOfPnt = int(lineDist / segDist) #此直线上分成的点数
    np_segPoints = np.empty([numOfPnt,3])
    dist = segDist
    for pnt in range(numOfPnt):
        delt_x = dist * math.sin(lineAzimuth)
        delt_y = dist * math.cos(lineAzimuth)
        np_segPoints[pnt,0] = np_StartAndEndPnt[0,0] + delt_x
        np_segPoints[pnt,1] = np_StartAndEndPnt[0,1] + delt_y
        dist = dist + segDist
    return np_segPoints

#利用给定的坐标通过查询其相近的范围内的点计算该坐标位置的平均高程
#np_point:该点坐标阵[1,3]；pcd_allPoints:参与计算的点云;points:参与平均高程计算的该坐标最近的点数
def getAverageElevate(np_point,pcd_allPoints,points):
    newpntRGB = [[0,0,1]]#将在屏幕上指定坐标的点作为锚点并将其涂成蓝色。
    pcd_allPoints.points = o3d.utility.Vector3dVector(np.vstack(((np.asarray(pcd_allPoints.points),np_point)))) #将该坐标作为一个新点加到点云中
    pcd_allPoints.colors = o3d.utility.Vector3dVector(np.vstack(((np.asarray(pcd_allPoints.colors),newpntRGB))))
    pcd_tree = o3d.geometry.KDTreeFlann(pcd_allPoints) #构造KD tree
    id_pickedpnt = np.asarray(pcd_allPoints.points).shape[0]-1 #最后加入的那一个点作为查找的锚点
    [k, idx, _] = pcd_tree.search_knn_vector_3d(pcd_allPoints.points[id_pickedpnt], points) #查询到锚点的距离最近的指定数量点。
    averageE = sum(np.asarray(pcd_allPoints.points)[idx[1:], 2])/points #计算最近点的高程平均值,并将该平均高程重新该坐标位置的高程
    np.asarray(pcd_allPoints.colors)[idx[1:], :] = [0, 1, 0]
    print(k)
    return averageE

#测试利用所选的两个点进行该直线上按一定距离定点和高程内插
np_pntLine = np.empty([2,3])
np_pntLine[0,:] = np_selectpnt[pick_p[0],1:4]
np_pntLine[1,:] = np_selectpnt[pick_p[1],1:4]
print("所选两点间方位角：" + str(math.degrees(getAzimuth(np_pntLine))) + "度; 距离：" + str(math.degrees(getDist(np_pntLine))))
np_getSegPnts = getCoordFromLine(np_pntLine,20)
#print(np_getSegPnts[[0,]])
for row in range(np_getSegPnts.shape[0]):
    np_getH = getAverageElevate(np_getSegPnts[[row,]],pcd_selected,10)
    print(np_getH)

'''
o3d.visualization.draw_geometries([pcd_selected],"按指定坐标位置获得的最近点")

