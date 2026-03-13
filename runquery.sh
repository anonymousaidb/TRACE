mkdir -p logs/$(date +'%Y-%m-%d')

log_file="logs/$(date +'%Y-%m-%d')/$(date +'%H-%M-%S').txt"


cmd="
taskset -c 10,12,14,16 \
./TSDMP \
--max_file_num 400 \
--source-dir ./plydata \
--data_dir ./data_buffer \
--thread-pool-size 100 \
--connection-pool-size 160 \
--rebuild 0 \
--dbname mydb \
--username myuser \
--host 127.0.0.1 \
--port 12369 \
--do_queries 1"

cmd="$cmd $@"

eval $cmd