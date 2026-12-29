from setuptools import setup

setup(
    name="subbots_pier",
    version="3.1.0",
    description="Pier wall marker recognition and grid localization for UBC Subbots",
    packages=["subbots_pier"],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/subbots_pier"]),
        ("share/subbots_pier", ["package.xml"]),
        ("share/subbots_pier/launch", ["launch/inspection.launch.py"]),
        ("share/subbots_pier/docs", ["docs/result.schema.json"]),
    ],
    python_requires=">=3.9",
    install_requires=["numpy>=1.22"],
    extras_require={
        "desktop": ["opencv-python>=4.6"],
        "headless": ["opencv-python-headless>=4.6"],
    },
    zip_safe=False,
    entry_points={
        "console_scripts": [
            "pier-grid = subbots_pier.cli:main",
            "pier_node = subbots_pier.ros_node:main",
            "pier_demo = subbots_pier.ros_demo:main",
        ]
    },
)
