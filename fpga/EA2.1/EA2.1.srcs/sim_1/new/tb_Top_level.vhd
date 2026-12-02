----------------------------------------------------------------------------------
-- Company: 
-- Engineer: 
-- 
-- Create Date: 12/02/2026 03:27:37 PM
-- Design Name: 
-- Module Name: tb_Top_level - Behavioral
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

entity tb_Top_level is
end tb_Top_level;

architecture sim of tb_Top_level is
   signal D1,D2 : std_logic:='0';
   signal Q : std_logic ; 

begin
   DUT : entity work.chapitre2
   port map(D1 => D1 ,D2 => D2,Q => Q);
   
stim : process
begin
   D1 <= '0' ; D2 <= '0' ; wait for 10 ns;
   assert Q='0' report "Erreur : 0 et 0 " severity error;
   
   D1 <= '1' ; D2 <= '0' ; wait for 10 ns;
   assert Q='0' report "Erreur : 1 et 0 " severity error; 
   
   D1 <= '0' ; D2 <= '1' ; wait for 10 ns;
   assert Q='0' report "Erreur : 0 et 1 " severity error;
   
   D1 <= '1' ; D2 <= '1' ; wait for 10 ns;
   assert Q='1' report "Erreur : 0 et 0 " severity error;  
   
   report "Fin de simulation" severity note;
   wait;
end process;



end sim;
