add_executable(wmx3c_contract contract.c)
target_compile_features(wmx3c_contract PRIVATE c_std_11)
target_link_libraries(wmx3c_contract PRIVATE wmx3c)
add_test(NAME wmx3c_contract COMMAND wmx3c_contract)

# Run manually on an idle Simulation engine only. This test drives axis 1.
add_executable(wmx3c_simulation simulation.c)
target_compile_features(wmx3c_simulation PRIVATE c_std_11)
target_link_libraries(wmx3c_simulation PRIVATE wmx3c)
