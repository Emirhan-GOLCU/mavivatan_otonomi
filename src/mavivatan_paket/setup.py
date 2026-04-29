import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'mavivatan_paket'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        # Launch dosyalarını kopyalayan satır (Hata aldığımız yer burasıydı, importları ekledik)
        (os.path.join('share', package_name, 'launch'), glob(os.path.join('launch', '*launch.[pxy][yma]*'))),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='yarkin',
    maintainer_email='yarkin@todo.todo',
    description='Mavi Vatan Otonom İDA Paketi',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'ilk_dugum = mavivatan_paket.ilk_dugum:main',
            'abone_dugumu = mavivatan_paket.abone_dugumu:main',
            'mavlink_motor = mavivatan_paket.mavlink_motor:main',
            'yolo_hedef_tespiti = mavivatan_paket.yolo_hedef_tespiti:main',
            'sensor_fuzyonu = mavivatan_paket.sensor_fuzyonu:main',
            'navigasyon_ve_karar = mavivatan_paket.navigasyon_ve_karar:main',
            'gorev_yoneticisi = mavivatan_paket.gorev_yoneticisi:main',
            'telemetri_merkezi = mavivatan_paket.telemetri_merkezi:main',
            'kanal_navigasyonu = mavivatan_paket.kanal_navigasyonu:main',
            'gps_navigasyon = mavivatan_paket.gps_navigasyon:main',

            # --- YEDEK MODÜLLER (ŞU AN DEVRE DIŞI) ---
            # 'engel_kacinma = mavivatan_paket.engel_kacinma:main',
        ],
    },
)