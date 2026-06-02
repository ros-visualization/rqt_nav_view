from setuptools import setup

package_name = 'rqt_nav_view'

setup(
    name=package_name,
    version='1.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml', 'plugin.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    author='Ze\'ev Klapow',
    maintainer='Alejandro Hernandez Cordero',
    maintainer_email='acordero@honurobotics.com',
    description='rqt_nav_view provides a gui for viewing navigation maps and paths.',
    license='BSD',
    entry_points={
        'console_scripts': [
            'rqt_nav_view = rqt_nav_view.main:main',
            'rqt_nav_view_demo = rqt_nav_view.demo_publisher:main',
        ],
    },
)
