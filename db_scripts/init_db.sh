#!/bin/bash

source ./set_db_path.sh

$DB_PATH/bin/psql -U postgres -h 127.0.0.1 -p $PGPORT -d postgres -c "CREATE USER myuser WITH PASSWORD 'mypassword';"

$DB_PATH/bin/psql -U postgres -h 127.0.0.1 -p $PGPORT -d postgres -c "ALTER USER myuser CREATEDB;"

$DB_PATH/bin/psql -U postgres -h 127.0.0.1 -p $PGPORT -d postgres -c "GRANT CONNECT ON DATABASE postgres TO myuser;"

$DB_PATH/bin/psql -U postgres -h 127.0.0.1 -p $PGPORT -d postgres -c "CREATE DATABASE mydb;"

$DB_PATH/bin/psql -U postgres -h 127.0.0.1 -p $PGPORT -d postgres -c "GRANT ALL PRIVILEGES ON DATABASE mydb TO myuser;"

$DB_PATH/bin/psql -U postgres -h 127.0.0.1 -p $PGPORT -d mydb -c "GRANT DELETE ON pg_largeobject TO myuser;"
$DB_PATH/bin/psql -U postgres -h 127.0.0.1 -p $PGPORT -d mydb -c "GRANT DELETE ON pg_largeobject_metadata TO myuser;"

$DB_PATH/bin/psql -U postgres -h 127.0.0.1 -p $PGPORT -d mydb -c "GRANT TRUNCATE ON pg_largeobject TO myuser;"
$DB_PATH/bin/psql -U postgres -h 127.0.0.1 -p $PGPORT -d mydb -c "GRANT TRUNCATE ON pg_largeobject_metadata TO myuser;"

echo "Regular user myuser has been successfully created and granted privileges. Database mydb has also been created and permissions assigned."
echo "myuser has been granted DELETE and TRUNCATE privileges on the pg_largeobject and pg_largeobject_metadata tables."
