# SPDX-License-Identifier: LicenseRef-CSSL-1.0

add_executable(test_srs_channel_extract
               test_srs_channel_extract.c
               ../nr_srs_channel_extract.c)
target_link_libraries(test_srs_channel_extract PRIVATE minimal_lib asn1_nr_rrc_hdrs)
target_include_directories(test_srs_channel_extract PRIVATE
                           ${CMAKE_SOURCE_DIR}
                           ${CMAKE_SOURCE_DIR}/openair2
                           ${CMAKE_SOURCE_DIR}/openair2/LAYER2/NR_MAC_gNB
                           ${CMAKE_SOURCE_DIR}/openair2/COMMON
                           ${CMAKE_SOURCE_DIR}/nfapi/open-nFAPI/nfapi/public_inc
)
add_dependencies(tests test_srs_channel_extract)
add_test(NAME test_srs_channel_extract COMMAND test_srs_channel_extract)
