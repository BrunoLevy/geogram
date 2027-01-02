*** Settings ***
Test Setup        Prepare Test
Test Teardown     Cleanup Test
Force Tags        Intersect    smoke    daily    daily_valgrind
Library           OperatingSystem
Library           lib/VorpatestLibrary.py

*** Test Cases ***
Overlapping coplanar facets are triangulated in the same way
    run command    test_coplanar_facets
