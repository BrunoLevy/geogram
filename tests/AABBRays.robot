*** Settings ***
Test Setup        Prepare Test
Test Teardown     Cleanup Test
Force Tags        AABB    smoke    daily    daily_valgrind
Library           OperatingSystem
Library           lib/VorpatestLibrary.py

*** Test Cases ***
Axis-aligned rays hit facets with bboxes that have the origin on a face
    run command    test_AABB_rays
