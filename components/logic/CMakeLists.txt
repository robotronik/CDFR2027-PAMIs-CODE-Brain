idf_component_register(SRCS "src/match.cpp" "src/identity.cpp" "src/logicTask.cpp" "src/Role.cpp" "src/Attacker.cpp" "src/Defender.cpp"
                       INCLUDE_DIRS "include"
                       REQUIRES pami controlLink ota)
