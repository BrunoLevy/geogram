*** Settings ***
Test Setup        Prepare Test
Test Teardown     Cleanup Test
Force Tags        FileConvert    smoke    daily    daily_valgrind
Library           OperatingSystem
Library           lib/VorpatestLibrary.py

*** Test Cases ***
ASCII files keep the coordinates of the vertices
    run command    test_ascii_precision
