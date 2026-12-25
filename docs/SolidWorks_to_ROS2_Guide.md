# الدليل الشامل لتصدير الروبوت من SolidWorks إلى ROS 2 (Jazzy) و Gazebo Harmonic

هذا الملف يلخص كل المشاكل التي واجهناها أثناء تصدير الروبوت (مثل rov_urdf و mtr) وكيفية حلها خطوة بخطوة، بالإضافة إلى الأكواد الجاهزة.

---

## 1. قواعد التصدير من SolidWorks
- **نقطة الأصل (Origin):** يجب وضع الـ Origin في المنتصف تماماً بين العجلات لضمان دوران الروبوت حول مركزه (Zero-turn).
- **المحاور:** محور X (للأمام)، Y (لليسار)، Z (للأعلى).
- **عزم القصور الذاتي (Inertia):** استخدم الأرقام الدقيقة التي يحسبها SolidWorks للمجسمات المعقدة ولا تستخدم الـ Macros التقريبية (مثل box_inertia).
- **ملفات Launch:** تجاهل أو احذف الملفات التي ينشئها SolidWorks تلقائياً داخل مجلد `launch` (مثل `display.launch`) لأنها مخصصة لـ ROS 1 ولن تعمل على نظامك.

---

## 2. تحويل الحزمة لتعمل على ROS 2 (حل مشكلة Catkin)
**الخطأ:** `Could not find a package configuration file provided by "catkin"` أو `Package 'mtr' not found`.
**السبب:** الأداة تصدر الحزمة بنظام بناء ROS 1 (Catkin). يجب تحويلها إلى (Ament).

**الحل:**
**أولاً: استبدل محتوى `package.xml` بهذا الكود:**
```xml
<?xml version="1.0"?>
<?xml-model href="http://download.ros.org/schema/package_format3.xsd" schematypens="http://www.w3.org/2001/XMLSchema"?>
<package format="3">
  <name>YOUR_PACKAGE_NAME</name>
  <version>1.0.0</version>
  <description>URDF package exported from SolidWorks</description>
  <maintainer email="user@todo.todo">user</maintainer>
  <license>TODO: License declaration</license>
  
  <buildtool_depend>ament_cmake</buildtool_depend>
  <exec_depend>robot_state_publisher</exec_depend>
  <exec_depend>joint_state_publisher_gui</exec_depend>
  <exec_depend>rviz2</exec_depend>
  <exec_depend>ros_gz_sim</exec_depend>
  <exec_depend>ros_gz_bridge</exec_depend>
  
  <export><build_type>ament_cmake</build_type></export>
</package>
```

**ثانياً: استبدل محتوى `CMakeLists.txt` بهذا الكود:**
```cmake
cmake_minimum_required(VERSION 3.8)
project(YOUR_PACKAGE_NAME)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY launch meshes urdf
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
```

---

## 3. معالجة أخطاء ملف الـ URDF
**الخطأ الأول:** `KDL does not support a root link with an inertia`
**الحل:** إضافة `dummy_link` بدون كتلة في بداية ملف الـ URDF ليكون هو الجذر:
```xml
<link name="dummy_link" />
<joint name="dummy_to_base" type="fixed">
  <parent link="dummy_link" />
  <child link="base_link" />
</joint>
```

**الخطأ الثاني:** انهيار Gazebo وظهور رسائل `Name collision` أو `Graph cycle detected`.
**الحل:** محاكي Gazebo يرفض أن يكون اسم الجزء (Link) مطابقاً لاسم المفصل (Joint). قم بتعديل أسماء المفاصل في ملف الـ URDF بإضافة `_joint` (مثل `FLW_joint` بدلاً من `FLW`).

---

## 4. إضافة خصائص محاكي Gazebo لملف URDF
في نهاية ملف `URDF` وقبل `</robot>`، أضف الألوان ونظام القيادة (Skid Steer):
```xml
  <gazebo reference="base_link">
    <material>Gazebo/White</material>
  </gazebo>
  <gazebo reference="FRW">
    <material>Gazebo/DarkGrey</material>
  </gazebo>
  <!-- قم بإضافة باقي العجلات... -->

  <gazebo>
    <plugin filename="gz-sim-diff-drive-system" name="gz::sim::systems::DiffDrive">
      <left_joint>FLW_joint</left_joint>
      <left_joint>BLW_joint</left_joint>
      <right_joint>FRW_joint</right_joint>
      <right_joint>BRW_joint</right_joint>
      <wheel_separation>0.28</wheel_separation>
      <wheel_radius>0.05</wheel_radius>
      <topic>cmd_vel</topic>
    </plugin>
  </gazebo>
```

---

## 5. ملفات التشغيل (Launch Files)

**الخطأ الشائع:** عدم العثور على ملفات `display.launch.py` في مسار `install`، أو رسالة `Unable to find file with URI [model://...]` في Gazebo.
**الحل:** كتابة ملفات بايثون صحيحة وضبط متغير البيئة `GZ_SIM_RESOURCE_PATH`.

### أ. ملف عرض RViz (`display.launch.py`)
```python
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    pkg_name = 'YOUR_PACKAGE_NAME'
    pkg_share = get_package_share_directory(pkg_name)
    urdf_file = os.path.join(pkg_share, 'urdf', f'{pkg_name}.urdf')

    with open(urdf_file, 'r') as infp:
        robot_desc = infp.read()

    return LaunchDescription([
        Node(package='robot_state_publisher', executable='robot_state_publisher', output='screen', parameters=[{'robot_description': robot_desc}]),
        Node(package='joint_state_publisher_gui', executable='joint_state_publisher_gui'),
        Node(package='rviz2', executable='rviz2', output='screen')
    ])
```

### ب. ملف تشغيل Gazebo (`gazebo.launch.py`)
```python
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

def generate_launch_description():
    pkg_name = 'YOUR_PACKAGE_NAME'
    pkg_share = get_package_share_directory(pkg_name)
    urdf_file = os.path.join(pkg_share, 'urdf', f'{pkg_name}.urdf')
    install_dir = os.path.join(pkg_share, '..')

    set_gazebo_resource_path = SetEnvironmentVariable(name='GZ_SIM_RESOURCE_PATH', value=install_dir)

    return LaunchDescription([
        set_gazebo_resource_path,
        Node(package='robot_state_publisher', executable='robot_state_publisher', output='screen', arguments=[urdf_file]),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource([os.path.join(get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')]),
            launch_arguments={'gz_args': 'empty.sdf -r'}.items()
        ),
        Node(package='ros_gz_sim', executable='create', arguments=['-name', pkg_name, '-file', urdf_file, '-x', '0', '-y', '0', '-z', '0.1'], output='screen'),
        Node(package='ros_gz_bridge', executable='parameter_bridge', arguments=['/cmd_vel@geometry_msgs/msg/Twist@gz.msgs.Twist'], output='screen')
    ])
```

---

## 6. أوامر البناء والتنظيف والتشغيل
- **لتنظيف البناء القديم:**
  `rm -rf build/YOUR_PACKAGE_NAME install/YOUR_PACKAGE_NAME`
- **لبناء الحزمة:**
  `colcon build --packages-select YOUR_PACKAGE_NAME`
- **لتحديث البيئة:**
  `source install/setup.bash`
- **لتشغيل RViz أو Gazebo:**
  `ros2 launch YOUR_PACKAGE_NAME display.launch.py`
  `ros2 launch YOUR_PACKAGE_NAME gazebo.launch.py`
- **للتحكم بالروبوت:**
  `ros2 run teleop_twist_keyboard teleop_twist_keyboard`

---

## 7. حفظ إعدادات RViz تلقائياً (RViz Config)
لتجنب إعادة ضبط إعدادات RViz يدوياً في كل مرة:
1. من داخل RViz، اضغط `File` -> `Save Config As` واحفظ الملف باسم `display.rviz` داخل مجلد جديد باسم `rviz` في مسار الحزمة.
2. عدل ملف `CMakeLists.txt` ليقوم بنسخ هذا المجلد، عبر إضافة كلمة `rviz` بجوار `launch meshes urdf` في قسم `install`.
3. في ملف `display.launch.py`، قم بتعريف مسار الملف:
   `rviz_config_file = os.path.join(pkg_share, 'rviz', 'display.rviz')`
   ثم قم بتمرير هذا المتغير داخل إعدادات عقدة RViz هكذا: `arguments=['-d', rviz_config_file]`

---

## 8. حلول مشاكل الحركة وفيزياء المحاكي (Gazebo Troubleshooting)

**أ. الروبوت لا يتحرك إطلاقاً رغم تشغيل أوامر التحكم:**
- **تطابق المفاصل:** تأكد أن أسماء المفاصل المكتوبة داخل بلوك إعدادات القيادة `plugin` (مثل `<left_joint>FLW_joint</left_joint>`) مطابقة **بالنص** للأسماء المعرفة في وسوم `<joint>` الخاصة بالعجلات في ملف الـ URDF.
- **تداخل الشاسيه مع الأرض:** إذا كان بطن الروبوت (base_link) يلامس الأرض، سيمنع الاحتكاك العجلات من دفع الروبوت. تأكد من رفع الروبوت عن طريق زيادة `wheel_radius` أو إزالة وسم `<collision>` الخاص بالـ `base_link` مؤقتاً للتجربة.

**ب. الروبوت ذو الدفع الرباعي (Skid-Steer) يرفض الانعطاف:**
- **ضبط الاحتكاك:** الروبوتات من هذا النوع تحتاج لنسبة انزلاق في العجلات لكي تدور في مكانها. أضف معاملي الاحتكاك `mu1` و `mu2` لكل عجلة داخل وسوم `<gazebo>` المخصصة للألوان:
```xml
  <gazebo reference="FRW"> <!-- ضع اسم الوصلة الخاصة بكل عجلة هنا -->
    <mu1>0.1</mu1>
    <mu2>0.1</mu2>
    <material>Gazebo/DarkGrey</material>
  </gazebo>
```

**ج. مفاتيح الحركة (teleop_twist_keyboard):**
- `i` : للأمام
- `,` : للخلف
- `j` : دوران لليسار
- `l` : دوران لليمين
- `k` : فرامل / توقف تام
