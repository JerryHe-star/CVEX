# MFC 相关设置只作用于本目录：CMAKE_MFC_FLAG / -D_AFXDLL 是目录作用域变量，
# 放在根 CMakeLists 会把静态库与控制台验证程序也拖上 MFC 运行时。
add_definitions(-D_AFXDLL)
# 界面里用了 OpenCV 的 C 风格 API（highgui_c.h 的 cvGetWindowHandle 等），
# 该分支由 OPENCV_4X 打开 —— 与上游工程一致
add_definitions(-DOPENCV_4X)
set(CMAKE_MFC_FLAG 2)
add_definitions(-DUNICODE -D_UNICODE)

add_executable(match_tool WIN32
    framework.h
    MatchTool.h
    MatchToolDlg.h
    pch.h
    resource.h
    targetver.h

    MatchTool.cpp
    MatchToolDlg.cpp
    pch.cpp

    MatchTool.rc
    MatchTool.Lang
    res/MatchTool.ico
    res/MatchTool.rc2
)

# 两套算法都在 shape_based_matching 这个静态库里（match::CreateShapeModel / match::CreateNccModel）
target_link_libraries(match_tool PRIVATE shape_based_matching)

# 多语言表要跟 exe 放一起
add_custom_command(TARGET match_tool POST_BUILD
    COMMAND ${CMAKE_COMMAND} -E copy_if_different
        ${CMAKE_CURRENT_SOURCE_DIR}/MatchTool.Lang
        $<TARGET_FILE_DIR:match_tool>
)

# OpenCV 的 world DLL 也拷到 exe 旁边，双击即可运行
add_custom_command(TARGET match_tool POST_BUILD
    COMMAND ${CMAKE_COMMAND} -E copy_if_different
        $<TARGET_FILE:opencv_world>
        $<TARGET_FILE_DIR:match_tool>
)
