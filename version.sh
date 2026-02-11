#!/bin/bash

version=`git describe --tag --dirty --long`
version_file="main/version.h"

echo "#ifndef VERSION_H" > $version_file
echo "#define VERSION \"${version}\"" >> $version_file
echo "#endif" >> $version_file

