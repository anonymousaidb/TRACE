#!/bin/bash

source ./set_db_path.sh

# ulimit -n 65535

#$DB_PATH/bin/postgres -D $DB_DATA_PATH

echo "Starting the PostgreSQL database service on port  $PGPORT..."
$DB_PATH/bin/pg_ctl -D $DB_DATA_PATH -o "-p $PGPORT" start



