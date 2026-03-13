mkdir -p logs/$(date +'%Y-%m-%d')

log_file="logs/$(date +'%Y-%m-%d')/$(date +'%H-%M-%S').txt"

taskset -c 10,12,14,16 \
./TSDMP \
--max_file_num 400000 \
--source-dir ./plydata \
--new_file_source ./new_data_to_insert \
--data_dir ./data_buffer \
--thread-pool-size 100 \
--connection-pool-size 160 \
--rebuild 0 \
--dbname mydb \
--username myuser \
--host 127.0.0.1 \
--port 9473 \
--do_queries 1 | stdbuf -oL tee "$log_file" && sync

