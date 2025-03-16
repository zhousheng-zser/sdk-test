cd build 
cmake .. -DCMAKE_BUILD_TYPE:STRING="Release" -DTOOLHAIN_TARGET_NAME:STRING="SOPHON" -DCMAKE_C_COMPILER:STRING="gcc-9" -DSDK:STRING="/root/install/opencv-sophon" -DCMAKE_CXX_COMPILER:STRING="g++-9" -DCMAKE_INSTALL_PREFIX:PATH="/root/zser/sdk-test/out/install/sophon" 
make -j4


export LD_LIBRARY_PATH=/root/install/opencv-sophon/lib:$LD_LIBRARY_PATH
cd bin
./sdk-test