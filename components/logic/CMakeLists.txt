idf_component_register(SRCS "src/match.cpp" "src/identity.cpp" "src/Logic.cpp" "src/attackerFSM.cpp" "src/defenderFSM.cpp" "src/drive.cpp"
                       INCLUDE_DIRS "include"
                       REQUIRES pami controlLink ota)
