#include "vex.h"
#include <iostream>
#include <fstream>
#include <sstream>
#include <string>
#include <algorithm>  // For std::replace

// Assuming MoveTo is defined in another file

void followPath(std::string FileName) {
    // Declare an ifstream object to open the file
    std::ifstream inputFile(FileName);
    
    if (!inputFile) {
        std::cerr << "Error opening file!" << std::endl;
        return;  // Exit the function if the file can't be opened
    }

    std::string line;
    double x, y;                    // To store the two floating-point numbers
    std::string directionStr;       // To temporarily store the direction string
    vex::directionType direction;   // To store the parsed direction
    if(Debugging == true) std::cout << "From: " <<  FileName << std::endl;

    // Read the file line by line
    while (std::getline(inputFile, line)) {
        
        // Skip empty lines
        if (line.empty()) {
            continue;
        }

        // Debugging: Output the raw line for confirmation
        //std::cout << "Raw line: " << line << std::endl;

        // Replace commas with spaces for easier parsing
        std::replace(line.begin(), line.end(), ',', ' '); 

        // Use a stringstream to parse the modified line
        std::istringstream ss(line);  
        
        // Read the x, y, and direction from the stringstream
        ss >> x >> y >> directionStr;  

        // If the line was malformed and failed to read the values
        if (ss.fail()) {
            std::cerr << "Error parsing line: " << line << std::endl;
            continue;  // Skip this line if parsing fails
        }

        // Debugging: Check the extracted values
        //std::cout << "Parsed values: x = " << x << ", y = " << y << ", direction = " << directionStr << std::endl;

        // Convert the direction string to vex::directionType
        if (directionStr == "forward") {
            direction = vex::directionType::fwd;
        } else if (directionStr == "reverse") {
            direction = vex::directionType::rev;
        } else {
            //std::cerr << "Unknown direction: " << directionStr << std::endl;
            continue;  // Skip this line if the direction is invalid
        } 
        if(Debugging == true)  std::cout << "MoveTo(" << x << ", " << y << ", " << directionStr << ");" << std::endl;


        // Call the MoveTo function with the parsed data
        MoveTo(x, y, direction);
    }

    inputFile.close();  // Close the file after reading
}
