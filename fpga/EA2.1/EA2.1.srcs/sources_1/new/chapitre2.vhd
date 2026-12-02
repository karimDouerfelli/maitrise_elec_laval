----------------------------------------------------------------------------------
-- Company: 
-- Engineer: 
-- 
-- Create Date: 12/01/2026 09:15:48 PM
-- Design Name: 
-- Module Name: chapitre2 - Behavioral
-- Project Name: 
-- Target Devices: 
-- Tool Versions: 
-- Description: 
-- 
-- Dependencies: 
-- 
-- Revision:
-- Revision 0.01 - File Created
-- Additional Comments:
-- 
----------------------------------------------------------------------------------


library IEEE;
use IEEE.STD_LOGIC_1164.ALL;

-- Uncomment the following library declaration if using
-- arithmetic functions with Signed or Unsigned values
--use IEEE.NUMERIC_STD.ALL;

-- Uncomment the following library declaration if instantiating
-- any Xilinx leaf cells in this code.
--library UNISIM;
--use UNISIM.VComponents.all;

entity chapitre2 is
    Port ( D1 : in STD_LOGIC;
           D2 : in STD_LOGIC;
           Q : out STD_LOGIC);
end chapitre2;

architecture Behavioral of chapitre2 is

begin
   Q <= D1;
   Q <= D2;
   Q <= not D1 after 5 us;
   Q <= (D1 and D2) after 5 us;




end Behavioral;
