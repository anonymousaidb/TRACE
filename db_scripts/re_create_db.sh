#!/bin/bash

source ./set_db_path.sh
./stop_db_server.sh
sleep 2
rm -r "$DB_DATA_PATH"
./create_db.sh
sleep 2
./start_db_server.sh
sleep 2
./init_db.sh
sleep 2
