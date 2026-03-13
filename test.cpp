#include <pqxx/pqxx>
#include <iostream>
int main() {
    try {
        pqxx::connection C("dbname=postgres user=postgres");
        std::cout << "Connected to " << C.dbname() << std::endl;
    } catch (const std::exception &e) {
        std::cerr << e.what() << std::endl;
        return 1;
    }
    return 0;
}