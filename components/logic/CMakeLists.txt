idf_component_register(SRCS "src/match.cpp" "src/identity.cpp" "src/Logic.cpp" "src/Role.cpp" "src/Attacker.cpp" "src/Defender.cpp" "src/drive.cpp"
                       INCLUDE_DIRS "include"
                       REQUIRES pami controlLink ota)
