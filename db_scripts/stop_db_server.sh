#!/bin/bash

source ./set_db_path.sh

echo "Stopping the PostgreSQL database service..."
timeout 10s $DB_PATH/bin/pg_ctl -D $DB_DATA_PATH stop

# $DB_PATH/bin/pg_ctl -D $DATA_DIR stop -m immediate
