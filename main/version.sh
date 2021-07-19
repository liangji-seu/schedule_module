#!/bin/bash

current_commit=`git rev-parse HEAD`
sed -i "s/\".*\"/\"${current_commit}\"/" version.h
