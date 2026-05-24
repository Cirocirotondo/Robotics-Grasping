from glob import glob
from setuptools import setup

package_name = "controllo_con_cubetto"

setup(
    name=package_name,
    version="0.0.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/controllo_con_cubetto"]),
        ("share/controllo_con_cubetto", ["package.xml"]),
        ("share/controllo_con_cubetto/launch", glob("launch/*.py")),
        ("share/controllo_con_cubetto/urdf", glob("urdf/*")),
        ("share/controllo_con_cubetto/config", glob("config/*")),
        ("share/controllo_con_cubetto/rviz", glob("rviz/*")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="tuo_nome",
    maintainer_email="tua_mail@example.com",
    description="Controllo cinematico FR3 con Gazebo",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "my_own_controller = controllo_con_cubetto.my_own_controller:main",
            "moveit_cartesian_step = controllo_con_cubetto.moveit_cartesian_step:main",
            "moveit_cartesian_step_pymoveit2 = controllo_con_cubetto.moveit_cartesian_step_pymoveit2:main",
            "moveit_cartesian_sequence_pool = controllo_con_cubetto.moveit_cartesian_sequence_pool:main",
            "blue_cube_visual_servo = controllo_con_cubetto.blue_cube_visual_servo:main",
            "blue_cube_velocity_servo = controllo_con_cubetto.blue_cube_velocity_servo:main",
        ],
    },
)
