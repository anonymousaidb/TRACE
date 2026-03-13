#!/bin/bash

source ./set_db_path.sh
echo $DB_PATH
DB_CONFIG_path="$DB_PATH/postgresql_local.conf"

# ulimit -n 65535

echo "Initializing the database..."
echo "123123123" > password.txt
chmod 600 password.txt
$DB_PATH/bin/initdb -D $DB_DATA_PATH --username=postgres --pwfile=password.txt
cp $DB_CONFIG_path $DB_DATA_PATH/postgresql.conf




*.ply *.obj -> pro -> db


1e6

1000 leaves

1000 blog leaf-id